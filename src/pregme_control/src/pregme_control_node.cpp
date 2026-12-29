// =============================================================================
// pregme_control_node：PreGME 机载控制节点
// -----------------------------------------------------------------------------
// 职责：
//   1. 订阅 PX4 经 uXRCE-DDS 暴露的状态/参考/原生控制量（八个输入话题）；
//   2. 在每个 tick 组装 SafetyInputs，交给 pregme::SafetyGate 裁决；
//   3. 发布 ESO 自身的状态（PregmeStatus）与安全事件（SafetyEvent）；
//   4. 仅在安全门明确放行时，向 PX4 写 OffboardControlMode、总推力和三轴
//      力矩（三个输出话题），绝不直接控制电机。
//
// 模式（见 pregme_core/types.hpp）：
//   0=Native 纯 PX4 原生，只观测；1=Shadow 影子对比，不写控制；
//   2=SITL 原生控制加有限补偿；3=完整 PreGME 推力和力矩。
// =============================================================================

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>

#include <eso_interfaces/msg/full_control_trace.hpp>
#include <eso_interfaces/msg/full_control_trace_v2.hpp>
#include <eso_interfaces/msg/full_control_limits.hpp>
#include <eso_interfaces/msg/full_control_pairing.hpp>
#include <eso_interfaces/msg/pregme_status.hpp>
#include <eso_interfaces/msg/pregme_allocation.hpp>
#include <eso_interfaces/msg/pregme_correction.hpp>
#include <eso_interfaces/msg/safety_event.hpp>
#include <pregme_control/runtime_config.hpp>
#include <pregme_control/shadow_observer.hpp>
#include <pregme_core/full_control.hpp>
#include <pregme_core/hover_admission.hpp>
#include <eso_interfaces/msg/hover_handover.hpp>
#include <pregme_core/safety_gate.hpp>
#include <pregme_core/simulation_clock_guard.hpp>
#include <pregme_core/timestamp_tracker.hpp>
#include <pregme_core/types.hpp>
#include <px4_msgs/msg/control_allocator_status.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/vehicle_angular_velocity.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_local_position_setpoint.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_thrust_setpoint.hpp>
#include <px4_msgs/msg/vehicle_torque_setpoint.hpp>

#ifdef PREGME_V118_READONLY
#include <pregme_control/source_time_guard.hpp>
#include <px4_msgs/msg/timesync_status.hpp>
#endif

namespace pregme_control
{

// Versioned names follow PX4 generate_topic_name(). Reject stale CMake caches.
#ifdef PREGME_V118_READONLY
static_assert(px4_msgs::msg::VehicleLocalPosition::MESSAGE_VERSION == 1 &&
  px4_msgs::msg::VehicleStatus::MESSAGE_VERSION == 4);
constexpr auto kLocalPosition = "/fmu/out/vehicle_local_position_v1";
constexpr auto kVehicleStatus = "/fmu/out/vehicle_status_v4";
constexpr std::int64_t kNativeStatusTimeoutNs = 750000000;  // 2 Hz Commander + jitter
#else
static_assert(px4_msgs::msg::VehicleLocalPosition::MESSAGE_VERSION == 0 &&
  px4_msgs::msg::VehicleStatus::MESSAGE_VERSION == 1);
constexpr auto kLocalPosition = "/fmu/out/vehicle_local_position";
constexpr auto kVehicleStatus = "/fmu/out/vehicle_status_v1";
constexpr std::int64_t kNativeStatusTimeoutNs = 0;  // inherit state_timeout
#endif

class PregmeControlNode final : public rclcpp::Node
{
public:
  PregmeControlNode()
  : Node("pregme_control")
  {
    // 启动顺序刻意固定：先声明并校验参数，任何不合法配置都在建立订阅/
    // 发布器之前就抛异常退出，避免节点带着错误参数进入运行状态。
    declare_parameters();
    config_ = read_config();
    const auto validation = validate_runtime_config(config_);
    if (!validation.valid) {
      throw std::invalid_argument("invalid PreGME configuration: " + validation.reason);
    }

    // 请求模式与输出开关用原子变量保存：timed tick 线程读取，参数回调线程
    // 写入，两者之间不加锁。
    requested_mode_.store(config_.mode);
    enable_control_output_.store(config_.enable_control_output);
    use_sim_time_ = get_parameter("use_sim_time").as_bool();
    if (config_.local_position_topic != kLocalPosition || config_.vehicle_status_topic != kVehicleStatus) {
      throw std::invalid_argument("PX4 topic versions do not match the compiled px4_msgs");
    }
#ifdef PREGME_V118_READONLY
    if (config_.mode != 0 || config_.enable_control_output || config_.allow_placeholder_in_sitl ||
      config_.has_placeholder || use_sim_time_)
    {
      throw std::invalid_argument("PX4 v1.18 C1 requires read-only mode 0 without SITL overrides");
    }
    RCLCPP_INFO(get_logger(), "PX4 v1.18 C1 read-only, control publishers disabled");
#endif
    declare_shadow_parameters();
    bounded_enabled_ = declare_parameter<bool>("bounded.enabled", false);
    bounded_gain_ = declare_parameter<double>("bounded.gain", 0.35);
    if (bounded_enabled_) {
      if (!shadow_ || !use_sim_time_ || !config_.allow_placeholder_in_sitl ||
        !std::isfinite(bounded_gain_) || bounded_gain_ < 0.0 || bounded_gain_ > 0.35)
      {
        throw std::invalid_argument("bounded compensation requires a SITL ESO profile and gain in [0, 0.35]");
      }
      correction_pub_ = create_publisher<eso_interfaces::msg::PregmeCorrection>(
        "/fmu/in/pregme_correction", 1);
    }
    const auto full_config = declare_full_control_parameters();
#ifdef PREGME_V118_READONLY
    if (full_config.mass_kg != 0.0) {
      throw std::invalid_argument("PX4 v1.18 C1 does not accept an active controller profile");
    }
#endif
    full_ready_ = pregme::algorithm_ready(full_config);
    if (full_ready_) {
      controller_.emplace(full_config);
      shadow_candidate_controller_.emplace(full_config);
    } else if (full_config.mass_kg != 0.0 || config_.mode == 3) {
      RCLCPP_ERROR(get_logger(), "Full control needs valid vehicle calibration and limits");
    }
    if (!shadow_candidate_controller_ && shadow_) {
      auto candidate_config = full_config;
      candidate_config.mass_kg = calibration_.mass_kg;
      candidate_config.inertia_frd_kg_m2 = calibration_.inertia_frd_kg_m2;
      candidate_config.thrust_n_per_unit = calibration_.thrust_n_per_unit;
      candidate_config.torque_nm_per_unit = calibration_.torque_nm_per_unit;
      candidate_config.derivative_cutoff_hz = config_.desired_attitude_derivative_cutoff_hz;
      candidate_config.input_match_tolerance_us = shadow_match_tolerance_us_;
      candidate_config.position.eso = shadow_position_eso_;
      candidate_config.attitude.eso = shadow_attitude_eso_;
      if (candidate_config.thrust_limit <= 0.0) {
        candidate_config.thrust_limit = 0.89;
        candidate_config.torque_limit = {0.06, 0.06, 0.035};
        candidate_config.thrust_rate_per_s = 1.6;
        candidate_config.torque_rate_per_s = {3.0, 3.0, 1.0};
      }
      if (pregme::is_valid(candidate_config)) {
        shadow_candidate_controller_.emplace(candidate_config);
      }
    }
    diagnostics_sensor_combined_topic_ = declare_parameter<std::string>(
      "diagnostics.sensor_combined_topic", "/fmu/out/sensor_combined");
    if (diagnostics_sensor_combined_topic_.size() <= 1U ||
      diagnostics_sensor_combined_topic_.front() != '/' ||
      diagnostics_sensor_combined_topic_.find(' ') != std::string::npos)
    {
      throw std::invalid_argument("diagnostics.sensor_combined_topic must be an absolute ROS topic");
    }
    hover_config_.enabled = declare_parameter<bool>("hover_handover.enabled", false);
    if (hover_config_.enabled && (!full_ready_ || !use_sim_time_ || !config_.allow_placeholder_in_sitl)) {
      throw std::invalid_argument("hover handover requires the calibrated SITL full controller");
    }
    hover_admission_ = pregme::HoverAdmission(hover_config_);
    if (bounded_enabled_ || full_ready_) {
      allocation_sub_ = create_subscription<eso_interfaces::msg::PregmeAllocation>(
        "/fmu/out/pregme_allocation", rclcpp::SensorDataQoS(),
        std::bind(&PregmeControlNode::on_applied, this, std::placeholders::_1));
    }
    // 预设 reason 字符串容量，避免周期性发布时反复分配内存。
    fault_reason_.reserve(384);
    status_message_.reason.reserve(384);
    event_message_.reason.reserve(384);
    // 夹具身份写入状态消息，使每条状态都可追溯到具体参数集与水印。
    status_message_.fixture_id = config_.fixture_id;
    status_message_.parameter_set_sha256 = config_.parameter_set_sha256;
    status_message_.fixture_watermark = config_.fixture_watermark;
    // v1.18 只读模式单独适配 Commander 的 500 ms 稳态发布周期。
    gate_ = pregme::SafetyGate(pregme::SafetyConfig{
        config_.state_timeout_ms * 1000000LL,
        config_.allocator_timeout_ms * 1000000LL,
        config_.state_timeout_ms * 1000000LL,
        config_.state_timeout_ms * 1000000LL, kNativeStatusTimeoutNs});

    // 参数回调负责运行期热更新（只允许 mode 与 enable_control_output）。
    // 必须在创建订阅之前安装，确保任何后续参数变更都经过安全校验。
    parameter_callback_handle_ = add_on_set_parameters_callback(
      std::bind(&PregmeControlNode::on_parameters, this, std::placeholders::_1));

    // 输入话题统一使用 SensorDataQoS（best-effort、小队列）：与 PX4 的
    // uXRCE-DDS 发布习惯一致，也避免过期数据在队列中堆积。
    const auto sensor_qos = rclcpp::SensorDataQoS();
#ifdef PREGME_V118_READONLY
    sync_sub_ = create_subscription<px4_msgs::msg::TimesyncStatus>(
      "/fmu/out/timesync_status", sensor_qos,
      std::bind(&PregmeControlNode::on_timesync, this, std::placeholders::_1));
#endif
    local_position_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      config_.local_position_topic, sensor_qos,
      std::bind(&PregmeControlNode::on_local_position, this, std::placeholders::_1));
    attitude_sub_ = create_subscription<px4_msgs::msg::VehicleAttitude>(
      config_.attitude_topic, sensor_qos,
      std::bind(&PregmeControlNode::on_attitude, this, std::placeholders::_1));
    angular_velocity_sub_ = create_subscription<px4_msgs::msg::VehicleAngularVelocity>(
      config_.angular_velocity_topic, sensor_qos,
      std::bind(&PregmeControlNode::on_angular_velocity, this, std::placeholders::_1));
    vehicle_status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      config_.vehicle_status_topic, sensor_qos,
      std::bind(&PregmeControlNode::on_vehicle_status, this, std::placeholders::_1));
    allocator_status_sub_ = create_subscription<px4_msgs::msg::ControlAllocatorStatus>(
      config_.allocator_status_topic, sensor_qos,
      std::bind(&PregmeControlNode::on_allocator_status, this, std::placeholders::_1));
    reference_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPositionSetpoint>(
      config_.reference_topic, sensor_qos,
      std::bind(&PregmeControlNode::on_reference, this, std::placeholders::_1));
    native_thrust_sub_ = create_subscription<px4_msgs::msg::VehicleThrustSetpoint>(
      config_.native_thrust_topic, sensor_qos,
      std::bind(&PregmeControlNode::on_native_thrust, this, std::placeholders::_1));
    native_torque_sub_ = create_subscription<px4_msgs::msg::VehicleTorqueSetpoint>(
      config_.native_torque_topic, sensor_qos,
      std::bind(&PregmeControlNode::on_native_torque, this, std::placeholders::_1));
    sensor_combined_sub_ = create_subscription<px4_msgs::msg::SensorCombined>(
      diagnostics_sensor_combined_topic_, sensor_qos,
      std::bind(&PregmeControlNode::on_sensor_combined, this, std::placeholders::_1));

#ifndef PREGME_V118_READONLY
    control_mode_sub_ = create_subscription<px4_msgs::msg::VehicleControlMode>(
      "/fmu/out/vehicle_control_mode", sensor_qos,
      [this](const px4_msgs::msg::VehicleControlMode & message) {
        if (message.timestamp <= control_mode_stamp_us_) {return;}
        control_mode_stamp_us_ = message.timestamp;
        control_mode_received_ns_ = steady_now_ns();
        native_control_ = message.flag_control_offboard_enabled &&
          message.flag_control_position_enabled && message.flag_control_velocity_enabled &&
          message.flag_control_attitude_enabled && message.flag_control_rates_enabled &&
          message.flag_control_allocation_enabled && !message.flag_control_termination_enabled;
        allocation_only_ = message.flag_control_offboard_enabled &&
          message.flag_control_allocation_enabled && !message.flag_control_position_enabled &&
          !message.flag_control_velocity_enabled && !message.flag_control_altitude_enabled &&
          !message.flag_control_climb_rate_enabled && !message.flag_control_acceleration_enabled &&
          !message.flag_control_attitude_enabled && !message.flag_control_rates_enabled &&
          !message.flag_control_termination_enabled;
      });
    land_sub_ = create_subscription<px4_msgs::msg::VehicleLandDetected>(
      "/fmu/out/vehicle_land_detected", sensor_qos,
      [this](const px4_msgs::msg::VehicleLandDetected & message) {
        if (message.timestamp <= land_stamp_us_) {
          return;
        }
        land_received_ns_ = steady_now_ns();
        land_stamp_us_ = message.timestamp;
        landed_ = message.landed && !message.freefall;
      });

#endif
    // ESO 自身诊断输出：状态按固定频率发布，事件只在边界变化时发布。
    hover_pub_ = create_publisher<eso_interfaces::msg::HoverHandover>("/eso/pregme/hover_handover", 10);
    pairing_pub_ = create_publisher<eso_interfaces::msg::FullControlPairing>("/eso/pregme/full_pairing", 10);
    limits_pub_ = create_publisher<eso_interfaces::msg::FullControlLimits>("/eso/pregme/full_limits", 10);
    trace_pub_ = create_publisher<eso_interfaces::msg::FullControlTrace>("/eso/pregme/full_trace", 10);
    trace_v2_pub_ = create_publisher<eso_interfaces::msg::FullControlTraceV2>("/eso/pregme/full_trace_v2", 10);
    status_pub_ = create_publisher<eso_interfaces::msg::PregmeStatus>("/eso/pregme/status", 10);
    event_pub_ = create_publisher<eso_interfaces::msg::SafetyEvent>(
      "/eso/pregme/safety_event", 10);

#ifndef PREGME_V118_READONLY
    land_request_pub_ = create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", 10);
    offboard_mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", 10);
    thrust_pub_ = create_publisher<px4_msgs::msg::VehicleThrustSetpoint>(
      "/fmu/in/vehicle_thrust_setpoint", 10);
    torque_pub_ = create_publisher<px4_msgs::msg::VehicleTorqueSetpoint>(
      "/fmu/in/vehicle_torque_setpoint", 10);

#endif
    // The timer is a safety watchdog. Full-control samples are consumed in the gyro callback.
    // status_rate_hz only throttles diagnostics, independently of simulator speed.
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / (full_ready_ ? 100.0 : config_.status_rate_hz))),
      std::bind(&PregmeControlNode::tick, this));

  }

private:
  // 事件来源：与 SafetyEvent.msg 中的 SOURCE_* 常量一一对应，用于告诉地面
  // 或日志分析端「是哪一路输入触发的这次事件」。
  enum class EventSource : std::uint8_t {
    Gate = eso_interfaces::msg::SafetyEvent::SOURCE_GATE,
    LocalPosition = eso_interfaces::msg::SafetyEvent::SOURCE_LOCAL_POSITION,
    Attitude = eso_interfaces::msg::SafetyEvent::SOURCE_ATTITUDE,
    AngularVelocity = eso_interfaces::msg::SafetyEvent::SOURCE_ANGULAR_VELOCITY,
    VehicleStatus = eso_interfaces::msg::SafetyEvent::SOURCE_VEHICLE_STATUS,
    AllocatorStatus = eso_interfaces::msg::SafetyEvent::SOURCE_ALLOCATOR_STATUS,
    Reference = eso_interfaces::msg::SafetyEvent::SOURCE_REFERENCE,
    NativeThrust = eso_interfaces::msg::SafetyEvent::SOURCE_NATIVE_THRUST,
    NativeTorque = eso_interfaces::msg::SafetyEvent::SOURCE_NATIVE_TORQUE,
    Parameters = eso_interfaces::msg::SafetyEvent::SOURCE_PARAMETERS,
    SimulationClock = eso_interfaces::msg::SafetyEvent::SOURCE_SIMULATION_CLOCK,
  };

  // 单调时钟（steady_clock）读取当前时间，单位纳秒。
  // 超时判断必须基于单调时钟而不是 ROS/仿真时间：仿真时间可能暂停或跳变，
  // 用它做超时会误报或漏报。
  static std::int64_t steady_now_ns() noexcept
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  // 向量数值有限性检查：用于把 NaN/Inf 数据挡在状态机之外。
  static bool finite3(const std::array<float, 3> & values) noexcept
  {
    return std::all_of(values.begin(), values.end(), [](const float value) {
      return std::isfinite(value);
    });
  }

  static bool finite4(const std::array<float, 4> & values) noexcept
  {
    return std::all_of(values.begin(), values.end(), [](const float value) {
      return std::isfinite(value);
    });
  }

  // 参数声明：这里的默认值是「安全默认」——Native 模式、控制输出关闭、
  // 不携带任何夹具数值。真正的取值由参数文件（config/*.yaml）覆盖，
  // 覆盖后的完整配置再由 read_config() 读出并校验。
  void declare_parameters()
  {
    // 运行模式与安全时序参数。
    declare_parameter<int>("mode", 0);
    declare_parameter<bool>("enable_control_output", false);
    declare_parameter<double>("status_rate_hz", 50.0);
    declare_parameter<int>("state_timeout_ms", 200);
    declare_parameter<int>("allocator_timeout_ms", 250);
    declare_parameter<bool>("allow_placeholder_in_sitl", false);
    declare_parameter<int>("simulation_clock_timeout_ms", 200);
    declare_parameter<int>("simulation_time_tolerance_ms", 100);
    // 夹具身份：id + 参数集哈希 + 水印。默认 none 表示不使用夹具。
    declare_parameter<bool>("fixture.has_placeholder", false);
    declare_parameter<std::string>("fixture.id", "none");
    declare_parameter<std::string>("fixture.parameter_set_sha256", "none");
    declare_parameter<std::string>("fixture.watermark", "none");
    // 夹具物理参数：质量、几何、对角惯量、期望采样周期与导数滤波截止频率。
    // 0.0 是「未提供」的哨兵值，启用夹具时由 validate_runtime_config()
    // 强制要求这些值为有限正数并保持内部自洽。
    declare_parameter<double>("fixture.body_mass_kg", 0.0);
    declare_parameter<double>("fixture.arm_mass_kg", 0.0);
    declare_parameter<double>("fixture.wheelbase_m", 0.0);
    declare_parameter<double>("fixture.inertia_xx_kg_m2", 0.0);
    declare_parameter<double>("fixture.inertia_yy_kg_m2", 0.0);
    declare_parameter<double>("fixture.inertia_zz_kg_m2", 0.0);
    declare_parameter<double>("fixture.expected_position_period_s", 0.0);
    declare_parameter<double>("fixture.expected_attitude_period_s", 0.0);
    declare_parameter<double>("fixture.minimum_period_s", 0.0);
    declare_parameter<double>("fixture.maximum_period_s", 0.0);
    declare_parameter<double>("fixture.desired_attitude_derivative_cutoff_hz", 0.0);
    // PX4 话题契约：默认值即冻结的接口约定，不允许在运行期修改。
    declare_parameter<std::string>("topics.local_position", kLocalPosition);
    declare_parameter<std::string>("topics.attitude", "/fmu/out/vehicle_attitude");
    declare_parameter<std::string>(
      "topics.angular_velocity", "/fmu/out/vehicle_angular_velocity");
    declare_parameter<std::string>("topics.vehicle_status", kVehicleStatus);
    declare_parameter<std::string>(
      "topics.allocator_status", "/fmu/out/control_allocator_status");
    declare_parameter<std::string>(
      "topics.reference", "/fmu/out/vehicle_local_position_setpoint");
    declare_parameter<std::string>(
      "topics.native_thrust", "/fmu/out/vehicle_thrust_setpoint");
    declare_parameter<std::string>(
      "topics.native_torque", "/fmu/out/vehicle_torque_setpoint");
  }

  pregme::Vector3d declare_vector_parameter(
    const std::string & name, const pregme::Vector3d & defaults)
  {
    const auto values = declare_parameter<std::vector<double>>(
      name, {defaults.begin(), defaults.end()});
    if (values.size() != defaults.size()) {
      throw std::invalid_argument(name + " must contain three doubles");
    }
    return {values[0], values[1], values[2]};
  }

  void declare_shadow_parameters()
  {
    const bool enabled = declare_parameter<bool>("shadow.enabled", false);
    const auto match_ms = declare_parameter<std::int64_t>("shadow.match_tolerance_ms", 60);
    const auto timeout_ms = declare_parameter<std::int64_t>("shadow.input_timeout_ms", 150);
    const double w = declare_parameter<double>("shadow.eso.w", 0.0);
    const double d = declare_parameter<double>("shadow.eso.d", -1.0);
    const auto observer_config = [&](const std::string & name) {
        return pregme::EsoConfig{
          declare_vector_parameter("shadow." + name + ".alpha", {}),
          declare_vector_parameter("shadow." + name + ".epsilon", {}),
          w, d, config_.minimum_period_s, config_.maximum_period_s};
      };

    ShadowConfig shadow_config{};
    shadow_config.position = observer_config("position");
    shadow_config.attitude = observer_config("attitude");
    shadow_config.calibration = {
      config_.body_mass_kg + config_.arm_mass_kg,
      {config_.inertia_xx_kg_m2, 0.0, 0.0, 0.0, config_.inertia_yy_kg_m2, 0.0,
        0.0, 0.0, config_.inertia_zz_kg_m2},
      declare_parameter<double>("shadow.thrust_n_per_unit", 0.0),
      declare_vector_parameter("shadow.torque_nm_per_unit", {})};
    if (!enabled) {
      return;
    }
    if (match_ms <= 0 || timeout_ms < match_ms || timeout_ms > 1000) {
      throw std::invalid_argument("shadow sample alignment and timeout are inconsistent");
    }
    shadow_config.match_tolerance_us = static_cast<std::uint64_t>(match_ms) * 1000;
    shadow_config.input_timeout_ns = timeout_ms * 1000000LL;
    if (!is_valid(shadow_config) || !config_.has_placeholder) {
      throw std::invalid_argument("shadow ESO requires valid gains and a watermarked calibration");
    }
    calibration_ = shadow_config.calibration;
    shadow_match_tolerance_us_ = shadow_config.match_tolerance_us;
    shadow_position_eso_ = shadow_config.position;
    shadow_attitude_eso_ = shadow_config.attitude;
    shadow_.emplace(shadow_config);
  }

  ShadowObserver * active_shadow() noexcept
  {
    const auto mode = requested_mode_.load();
    return shadow_ && (mode == 1 || (mode == 2 && bounded_enabled_)) &&
           !allocation_only_ ? &*shadow_ : nullptr;
  }

  pregme::FullControlConfig declare_full_control_parameters()
  {
    const auto scalar = [this](const std::string & name, double value) {
        return declare_parameter<double>("full_control." + name, value);
      };
    const auto triple = [this](const std::string & name, pregme::Vector3d defaults) {
        return declare_vector_parameter("full_control." + name, defaults);
      };
    const double min_period = scalar("minimum_period_s", 0.001);
    const double max_period = scalar("maximum_period_s", 0.15);
    const double w = scalar("eso.w", 0.5);
    const double d = scalar("eso.d", 5.0);

    pregme::FullControlConfig control{};
    control.mass_kg = scalar("mass_kg", 0.0);
    const auto inertia = triple("inertia_diagonal_kg_m2", {});
    control.inertia_frd_kg_m2 = {
      inertia[0], 0.0, 0.0, 0.0, inertia[1], 0.0, 0.0, 0.0, inertia[2]};
    control.derivative_cutoff_hz = scalar("derivative_cutoff_hz", 20.0);
    control.thrust_n_per_unit = scalar("thrust_n_per_unit", 0.0);
    control.torque_nm_per_unit = triple("torque_nm_per_unit", {});
    control.input_match_tolerance_us = static_cast<std::uint64_t>(declare_parameter<std::int64_t>(
      "full_control.input_match_tolerance_us", 60000));
    control.clip_duration_ms = declare_parameter<std::int64_t>(
      "full_control.clip_duration_ms", control.clip_duration_ms);
    control.thrust_limit = scalar("thrust_limit", 0.0);
    control.torque_limit = triple("torque_limit", {});
    control.thrust_rate_per_s = scalar("thrust_rate_per_s", 0.0);
    control.torque_rate_per_s = triple("torque_rate_per_s", {});
    control.takeoff_height_m = scalar("takeoff_height_m", control.takeoff_height_m);
    control.takeoff_time_s = scalar("takeoff_time_s", control.takeoff_time_s);
    control.hover_time_s = scalar("hover_time_s", control.hover_time_s);
    control.translation_ned_m = triple("translation_ned_m", control.translation_ned_m);
    control.yaw_change_rad = scalar("yaw_change_rad", control.yaw_change_rad);
    control.maneuver_time_s = scalar("maneuver_time_s", control.maneuver_time_s);
    const auto tracking = [&](const std::string & channel, const pregme::TrackingConfig & defaults) {
        return pregme::TrackingConfig{
          {triple(channel + ".rho_0", defaults.envelope.rho_0),
            triple(channel + ".rho_inf", defaults.envelope.rho_inf),
            triple(channel + ".l", defaults.envelope.l)},
          triple(channel + ".preset_c", {5.0, 5.0, 5.0}),
          triple(channel + ".lambda", defaults.lambda),
          triple(channel + ".gain", defaults.gain),
          {triple(channel + ".eso.alpha", defaults.eso.alpha),
            triple(channel + ".eso.epsilon", defaults.eso.epsilon),
            w, d, min_period, max_period}};
      };
    control.position = tracking(
      "position", {{{3.0, 3.0, 3.0}, {0.05, 0.05, 0.05}, {1.0, 1.0, 1.0}}, {},
        {3.0, 3.0, 3.0}, {3.0, 3.0, 3.0}, {{0.1, 0.1, 0.1}, {0.5, 0.5, 0.5}}});
    control.attitude = tracking(
      "attitude", {{{0.4, 0.4, 0.4}, {0.06, 0.06, 0.06}, {1.0, 1.0, 1.0}}, {},
        {14.0, 14.0, 10.0}, {12.0, 12.0, 10.0}, {{1.0, 1.0, 1.0}, {0.25, 0.25, 0.25}}});
    return control;
  }

  // 把 ROS 参数读取为扁平结构体。字段与 declare_parameters() 一一对应，
  // 这里不设默认值，因为默认值已在声明阶段确定。
  RuntimeConfig read_config() const
  {
    RuntimeConfig config{};
    config.mode = get_parameter("mode").as_int();
    config.enable_control_output = get_parameter("enable_control_output").as_bool();
    config.status_rate_hz = get_parameter("status_rate_hz").as_double();
    config.state_timeout_ms = get_parameter("state_timeout_ms").as_int();
    config.allocator_timeout_ms = get_parameter("allocator_timeout_ms").as_int();
    config.allow_placeholder_in_sitl = get_parameter("allow_placeholder_in_sitl").as_bool();
    config.simulation_clock_timeout_ms = get_parameter("simulation_clock_timeout_ms").as_int();
    config.simulation_time_tolerance_ms = get_parameter("simulation_time_tolerance_ms").as_int();
    config.has_placeholder = get_parameter("fixture.has_placeholder").as_bool();
    config.fixture_id = get_parameter("fixture.id").as_string();
    config.parameter_set_sha256 = get_parameter("fixture.parameter_set_sha256").as_string();
    config.fixture_watermark = get_parameter("fixture.watermark").as_string();
    config.body_mass_kg = get_parameter("fixture.body_mass_kg").as_double();
    config.arm_mass_kg = get_parameter("fixture.arm_mass_kg").as_double();
    config.wheelbase_m = get_parameter("fixture.wheelbase_m").as_double();
    config.inertia_xx_kg_m2 = get_parameter("fixture.inertia_xx_kg_m2").as_double();
    config.inertia_yy_kg_m2 = get_parameter("fixture.inertia_yy_kg_m2").as_double();
    config.inertia_zz_kg_m2 = get_parameter("fixture.inertia_zz_kg_m2").as_double();
    config.expected_position_period_s =
      get_parameter("fixture.expected_position_period_s").as_double();
    config.expected_attitude_period_s =
      get_parameter("fixture.expected_attitude_period_s").as_double();
    config.minimum_period_s = get_parameter("fixture.minimum_period_s").as_double();
    config.maximum_period_s = get_parameter("fixture.maximum_period_s").as_double();
    config.desired_attitude_derivative_cutoff_hz =
      get_parameter("fixture.desired_attitude_derivative_cutoff_hz").as_double();
    config.local_position_topic = get_parameter("topics.local_position").as_string();
    config.attitude_topic = get_parameter("topics.attitude").as_string();
    config.angular_velocity_topic = get_parameter("topics.angular_velocity").as_string();
    config.vehicle_status_topic = get_parameter("topics.vehicle_status").as_string();
    config.allocator_status_topic = get_parameter("topics.allocator_status").as_string();
    config.reference_topic = get_parameter("topics.reference").as_string();
    config.native_thrust_topic = get_parameter("topics.native_thrust").as_string();
    config.native_torque_topic = get_parameter("topics.native_torque").as_string();
    return config;
  }

  // 判断某个参数是否由本节点声明并管理。
  // 只有本节点拥有的参数才受「启动期参数不可运行期修改」规则约束；
  // 未拥有的参数直接跳过，交给其他回调处理。
  static bool owned_parameter(const std::string & name)
  {
    return name == "mode" || name == "enable_control_output" || name == "status_rate_hz" ||
           name == "state_timeout_ms" || name == "allocator_timeout_ms" ||
           name == "allow_placeholder_in_sitl" || name == "simulation_clock_timeout_ms" ||
           name == "simulation_time_tolerance_ms" || name == "use_sim_time" ||
           name.rfind("topics.", 0) == 0 || name.rfind("fixture.", 0) == 0 ||
           name.rfind("bounded.", 0) == 0 || name.rfind("full_control.", 0) == 0 ||
           name.rfind("shadow.", 0) == 0 || name.rfind("diagnostics.", 0) == 0 ||
           name.rfind("hover_handover.", 0) == 0;
  }

  // ROS 参数热更新回调。采用「先全部校验、再一次性提交」的两阶段策略：
  // 循环里只写局部变量 mode/enable，任何一项校验失败都直接返回失败，
  // 已经通过校验的参数也不会被部分应用。
  rcl_interfaces::msg::SetParametersResult on_parameters(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result{};
    result.successful = false;
    auto mode = requested_mode_.load();
    auto enable = enable_control_output_.load();

    for (const auto & parameter : parameters) {
      // 任何启动期参数（超时、话题、夹具值等）都不允许运行期修改；
      // 返回失败会让整批参数变更一起被拒绝。
      if (owned_parameter(parameter.get_name()) &&
        !is_runtime_mutable_parameter(parameter.get_name()))
      {
        result.reason = parameter.get_name() + " is startup-only; restart the node to change it";
        return result;
      }
      // 模式切换：类型和取值必须同时合法，避免字符串或越界值被写入。
      if (parameter.get_name() == "mode") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
          result.reason = "mode must be an integer";
          return result;
        }
        mode = parameter.as_int();
        if (mode < 0 || mode > 3) {
          result.reason = "mode must be in [0, 3]";
          return result;
        }
      } else if (parameter.get_name() == "enable_control_output") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
          result.reason = "enable_control_output must be boolean";
          return result;
        }
        enable = parameter.as_bool();
      }
    }

#ifdef PREGME_V118_READONLY
    if (mode != 0 || enable) {
      result.reason = "PX4 v1.18 C1 is read-only";
      return result;
    }
#endif
    // 全部校验通过后一次性提交到原子变量。
    if (mode != requested_mode_.load()) {
      if (shadow_) {
        shadow_->reset();
        last_shadow_status_ns_ = 0;
      }
      reset_shadow_candidate(true);
    }
    if (mode != 2) {
      bounded_session_ = 0;
      correction_started_ns_ = 0;
      clipping_since_ns_ = 0;
    }
    requested_mode_.store(mode);
    enable_control_output_.store(enable);
    // 回到 Native/Shadow 视为退出主动控制：下一个 tick 清除 reentry 锁存，
    // 允许之后重新进入模式 2/3（这是解除重入故障的唯一途径）。
    if (mode <= static_cast<std::int64_t>(pregme::Mode::Shadow)) {
      reentry_clear_requested_ = true;
    }
    result.successful = true;
    result.reason = "ok";
    return result;
  }

#ifdef PREGME_V118_READONLY
  static std::int64_t wall_now_us() noexcept
  {
    return std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  }

  bool check_clock(std::int64_t wall, std::int64_t steady)
  {
    const bool ok = source_clock_.trusted(wall, steady);
    if (!ok && clock_ready_) {
      // No old sample or watermark may survive a lost time base.
      start_new_px4_time_epoch(0);
      pending_event_source_ = EventSource::Gate;
    }
    clock_ready_ = ok;
    return ok;
  }

  void on_timesync(const px4_msgs::msg::TimesyncStatus & msg)
  {
    const auto steady = steady_now_ns() / 1000;
    const auto wall = wall_now_us();
    if (msg.source_protocol == px4_msgs::msg::TimesyncStatus::SOURCE_PROTOCOL_DDS) {
      source_clock_.observe(wall, steady, msg.timestamp, msg.remote_timestamp,
        msg.observed_offset, msg.estimated_offset, msg.round_trip_time);
    } else {
      source_clock_.reset();
    }
    check_clock(wall, steady);
  }

  SourceSampleTime & sample_time(EventSource source)
  {
    return source_times_[static_cast<std::size_t>(source)];
  }

  // Run before high-water tracking, especially before interpreting a status
  // regression as a new PX4 epoch. A duplicate can never renew the age budget.
  bool admit_source(
    const pregme::TimestampTracker & tracker, std::uint64_t stamp,
    std::uint64_t publication, EventSource source)
  {
    const auto steady = steady_now_ns() / 1000;
    const auto wall = wall_now_us();
    if (!check_clock(wall, steady) ||
      (stamp != 0 && stamp == tracker.high_water_us()))
    {
      return false;
    }
    const auto limit = source == EventSource::VehicleStatus ? kNativeStatusTimeoutNs / 1000 :
      1000 * (source == EventSource::AllocatorStatus ?
      config_.allocator_timeout_ms : config_.state_timeout_ms);
    auto & sample = sample_time(source);
    if (!source_clock_.in_epoch(stamp) || !SourceTimeGuard::fresh(stamp, publication, wall, limit)) {
      if (!sample.rejected) {
        pending_timestamp_event_ = true;
        pending_event_source_ = source;
      }
      sample.rejected = true;
      return false;
    }
    // Normal out-of-order samples go to the existing regression latch.
    if (stamp > tracker.high_water_us() || source == EventSource::VehicleStatus) {
      sample.accept(stamp, wall, steady, limit);
    }
    return true;
  }

  void expire_source_times(std::int64_t wall, std::int64_t steady)
  {
    check_clock(wall, steady);
    // Once a validity bit is cleared only an accepted callback can set it again.
    const auto current = [&](EventSource src, const pregme::TimestampTracker & tracker) {
        return clock_ready_ && !tracker.fault_latched() && sample_time(src).current(wall, steady);
      };
    local_valid_ &= current(EventSource::LocalPosition, local_timestamp_);
    attitude_valid_ &= current(EventSource::Attitude, attitude_timestamp_);
    angular_velocity_valid_ &= current(EventSource::AngularVelocity, angular_velocity_timestamp_);
    vehicle_status_valid_ &= current(EventSource::VehicleStatus, vehicle_status_timestamp_);
    allocator_status_valid_ &= current(EventSource::AllocatorStatus, allocator_timestamp_);
    reference_valid_ &= current(EventSource::Reference, reference_timestamp_);
    native_thrust_valid_ &= current(EventSource::NativeThrust, native_thrust_timestamp_);
    native_torque_valid_ &= current(EventSource::NativeTorque, native_torque_timestamp_);
  }
#endif

  // 所有消息共用的时间戳闸门：
  //   - InvalidZero / Regression：异常时间戳，锁存 reentry 并登记事件来源，
  //     本帧消息被丢弃；
  //   - First / Advanced：新数据，返回 true，允许后续处理；
  //   - Duplicate：重复时间戳，返回 false，不刷新状态（避免陈旧数据续命）。
  bool accept_timestamp(
    pregme::TimestampTracker & tracker, const std::uint64_t timestamp_us,
    const EventSource source, [[maybe_unused]] const std::uint64_t publication_us)
  {
#ifdef PREGME_V118_READONLY
    if (!admit_source(tracker, timestamp_us, publication_us, source)) {
      return false;
    }
#endif
    const auto result = tracker.observe(timestamp_us);
    if (result == pregme::TimestampResult::InvalidZero ||
      result == pregme::TimestampResult::Regression)
    {
      const bool native_observation = source == EventSource::Reference ||
        source == EventSource::NativeThrust || source == EventSource::NativeTorque;
      const auto mode = requested_mode_.load();
      if ((mode == 3 && native_observation) || (mode == 1 && source == EventSource::Reference)) {
        return false;
      }
      if (auto * shadow = active_shadow()) {
        const auto status = result == pregme::TimestampResult::Regression ?
          pregme::EsoStatus::TimestampRegression : pregme::EsoStatus::InvalidZeroTimestamp;
        switch (source) {
          case EventSource::LocalPosition: shadow->invalidate_position(status); break;
          case EventSource::AngularVelocity: shadow->invalidate_attitude(status); break;
          case EventSource::Attitude: shadow->clear_orientation(status); break;
          case EventSource::NativeThrust: shadow->clear_thrust(status); break;
          case EventSource::NativeTorque: shadow->clear_torque(status); break;
          default: break;
        }
      }
      pending_timestamp_event_ = true;
      pending_event_source_ = source;
      reentry_required_ = true;
      return false;
    }
    return pregme::timestamp_is_new(result);
  }

  // 任一路通道锁存了时间戳故障即为真。用于组装 SafetyInputs.timestamp_monotonic。
  bool any_timestamp_fault(bool include_native, bool include_reference) const noexcept
  {
    return local_timestamp_.fault_latched() || attitude_timestamp_.fault_latched() ||
           angular_velocity_timestamp_.fault_latched() || vehicle_status_timestamp_.fault_latched() ||
           allocator_timestamp_.fault_latched() ||
           (include_reference && reference_timestamp_.fault_latched()) ||
           (include_native &&
           (native_thrust_timestamp_.fault_latched() || native_torque_timestamp_.fault_latched()));
  }

  // PX4 时间戳整体回退意味着飞控重启、SITL 重开或时间基准切换，不是普通
  // 的单通道抖动。此时不能只报一次故障，而要把整个输入世界清空：
  //   - 重置所有时间戳跟踪器和仿真时钟守卫；
  //   - 作废所有通道的 valid 标志与接收时刻；
  //   - 清除解锁/Offboard/失效保护和估计器复位计数；
  //   - 以本帧 vehicle_status 时间重新播种时间基准，并锁存重入要求。
  // 这样后续消息会以 First/Advanced 重新建立基线，而不是被误判为回退。
  void start_new_px4_time_epoch(const std::uint64_t vehicle_status_timestamp_us)
  {
    local_timestamp_.reset();
    attitude_timestamp_.reset();
    angular_velocity_timestamp_.reset();
    vehicle_status_timestamp_.reset();
    allocator_timestamp_.reset();
    reference_timestamp_.reset();
    native_thrust_timestamp_.reset();
    native_torque_timestamp_.reset();
    simulation_clock_guard_.reset();
    if (shadow_) {shadow_->reset();}
    reset_shadow_candidate(true);
    imu_timestamp_.reset();
    imu_valid_ = false;
    imu_received_ns_ = 0;
    imu_sample_us_ = 0;
    imu_integral_dt_us_ = 0;
    imu_clipping_ = 0;
    imu_specific_force_frd_ = {};
    applied_ = eso_interfaces::msg::PregmeAllocation{};
    applied_ns_ = 0;
    bounded_session_ = 0;
    land_received_ns_ = 0;
    land_stamp_us_ = 0;
    control_mode_received_ns_ = 0;
    control_mode_stamp_us_ = 0;
    native_control_ = false;
    native_pair_ = {};
    native_pair_sample_us_ = native_pair_publication_us_ = native_pair_allocation_us_ = 0;
    native_pair_received_ns_ = 0;
    native_thrust_publication_us_ = native_torque_publication_us_ = 0;
    native_thrust_history_.clear(); native_torque_history_.clear(); native_allocation_history_.clear();
    offboard_since_ns_ = 0;

    local_valid_ = false;
    attitude_valid_ = false;
    angular_velocity_valid_ = false;
    allocator_status_valid_ = false;
    reference_valid_ = false;
    native_thrust_valid_ = false;
    native_torque_valid_ = false;
    vehicle_status_valid_ = false;
    local_received_ns_ = 0;
    attitude_received_ns_ = 0;
    angular_velocity_received_ns_ = 0;
    vehicle_status_received_ns_ = 0;
    allocator_status_received_ns_ = 0;
    reference_received_ns_ = 0;
    native_thrust_received_ns_ = 0;
    native_torque_received_ns_ = 0;
    armed_ = false;
    offboard_ = false;
    failsafe_ = false;
    local_reset_initialized_ = false;
    attitude_reset_initialized_ = false;
    local_reset_counters_ = {};
    attitude_reset_counter_ = 0;

    // 用当前帧重新建立该通道基线，并登记一次 ResetPx4TimeEpoch 事件。
#ifdef PREGME_V118_READONLY
    // A fresh status rollback already passed admit_source(). Preserve just that
    // budget for the new epoch. Clock loss has no seed.
    const auto status_time = sample_time(EventSource::VehicleStatus);
    source_times_ = {};
    state_ = {};
    unallocated_thrust_ = {};
    unallocated_torque_ = {};
    if (vehicle_status_timestamp_us != 0) {
      sample_time(EventSource::VehicleStatus) = status_time;
    }
#endif
    if (vehicle_status_timestamp_us != 0) {
      vehicle_status_timestamp_.observe(vehicle_status_timestamp_us);
    }
    pending_timestamp_event_ = true;
    pending_event_source_ = EventSource::VehicleStatus;
    pending_reset_reason_flags_ |= pregme::ResetPx4TimeEpoch;
    last_reset_reason_flags_ = pending_reset_reason_flags_;
    ++reset_count_;
    reentry_required_ = true;
  }

  // 局部位置/速度（NED）。valid 要求 xy/z 位置和 xy/z 速度四个有效位同时
  // 为真，并且数值有限。
  void on_local_position(const px4_msgs::msg::VehicleLocalPosition::SharedPtr message)
  {
    if (!accept_timestamp(
        local_timestamp_, message->timestamp_sample, EventSource::LocalPosition, message->timestamp))
    {
      return;
    }
    local_received_ns_ = steady_now_ns();
    state_.local_position_timestamp_sample_us = message->timestamp_sample;
    state_.position_ned = {message->x, message->y, message->z};
    state_.velocity_ned = {message->vx, message->vy, message->vz};
    local_finite_ = finite3(state_.position_ned) && finite3(state_.velocity_ned);
    local_valid_ = message->xy_valid && message->z_valid && message->v_xy_valid &&
      message->v_z_valid && local_finite_;

    // 估计器复位检测：PX4 在 EKF 重置位置/速度时会递增对应的 reset_counter。
    // 首帧只记录基线（本地坐标可能与上次会话无关）；之后计数器变化即视为
    // 一次估计器复位，记录原因位并要求重新进入主动模式。
    std::uint32_t reset_reasons = pregme::ResetNone;
    if (local_reset_initialized_) {
      if (message->xy_reset_counter != local_reset_counters_[0]) {
        reset_reasons |= pregme::ResetPositionXY;
      }
      if (message->z_reset_counter != local_reset_counters_[1]) {
        reset_reasons |= pregme::ResetPositionZ;
      }
      if (message->vxy_reset_counter != local_reset_counters_[2]) {
        reset_reasons |= pregme::ResetVelocityXY;
      }
      if (message->vz_reset_counter != local_reset_counters_[3]) {
        reset_reasons |= pregme::ResetVelocityZ;
      }
    }
    local_reset_counters_ = {
      message->xy_reset_counter, message->z_reset_counter,
      message->vxy_reset_counter, message->vz_reset_counter};
    local_reset_initialized_ = true;
    if (reset_reasons != pregme::ResetNone) {
      pending_reset_reason_flags_ |= reset_reasons;
      last_reset_reason_flags_ = reset_reasons;
      ++reset_count_;
      pending_event_source_ = EventSource::LocalPosition;
      reentry_required_ = true;
      if (shadow_) {shadow_->reset();}
      reset_shadow_candidate(true);
      return;
    }
    if (controller_ && local_valid_) {
      controller_->record_position(state_.position_ned, state_.velocity_ned, message->timestamp_sample);
    }
    if (shadow_candidate_controller_ && local_valid_) {
      shadow_candidate_controller_->record_position(
        state_.position_ned, state_.velocity_ned, message->timestamp_sample);
    }
    if (auto * shadow = active_shadow()) {
      if (local_valid_) {
        shadow->position_sample(state_.velocity_ned, message->timestamp_sample, local_received_ns_);
      } else {
        shadow->invalidate_position(
          local_finite_ ? pregme::EsoStatus::NeedsReset : pregme::EsoStatus::NonfiniteInput);
      }
    }
  }

  // 姿态四元数（w,x,y,z，机体系到 NED）。除有限性外还检查范数平方落在
  // [0.81, 1.21]，即 |q| 约在 [0.9, 1.1]，容忍浮点/滤波误差的同时拒绝
  // 明显未归一化或损坏的四元数。
  void on_attitude(const px4_msgs::msg::VehicleAttitude::SharedPtr message)
  {
    if (!accept_timestamp(
        attitude_timestamp_, message->timestamp_sample, EventSource::Attitude, message->timestamp))
    {
      return;
    }
    attitude_received_ns_ = steady_now_ns();
    state_.attitude_timestamp_sample_us = message->timestamp_sample;
    std::copy(message->q.begin(), message->q.end(), state_.attitude_wxyz.begin());
    const float norm_squared =
      state_.attitude_wxyz[0] * state_.attitude_wxyz[0] +
      state_.attitude_wxyz[1] * state_.attitude_wxyz[1] +
      state_.attitude_wxyz[2] * state_.attitude_wxyz[2] +
      state_.attitude_wxyz[3] * state_.attitude_wxyz[3];
    attitude_finite_ = finite4(state_.attitude_wxyz);
    attitude_valid_ = attitude_finite_ && norm_squared >= 0.81F && norm_squared <= 1.21F;

    // 与位置通道同理：quat_reset_counter 变化表示姿态估计被重置。
    if (attitude_reset_initialized_ &&
      message->quat_reset_counter != attitude_reset_counter_)
    {
      pending_reset_reason_flags_ |= pregme::ResetAttitude;
      last_reset_reason_flags_ = pregme::ResetAttitude;
      ++reset_count_;
      pending_event_source_ = EventSource::Attitude;
      reentry_required_ = true;
      if (shadow_) {shadow_->reset();}
      reset_shadow_candidate(true);
    }
    attitude_reset_counter_ = message->quat_reset_counter;
    attitude_reset_initialized_ = true;
    if (controller_ && attitude_valid_) {
      controller_->record_attitude(state_.attitude_wxyz, message->timestamp_sample);
    }
    if (shadow_candidate_controller_ && attitude_valid_) {
      shadow_candidate_controller_->record_attitude(
        state_.attitude_wxyz, message->timestamp_sample);
    }
    if (auto * shadow = active_shadow()) {
      if (attitude_valid_) {
        shadow->record_attitude(
          state_.attitude_wxyz, message->timestamp_sample, attitude_received_ns_);
      } else {
        shadow->clear_orientation(pregme::EsoStatus::NonfiniteInput);
      }
    }
  }

  // 机体角速度（FRD）。仅要求数值有限；valid 直接跟随有限性检查。
  void on_angular_velocity(const px4_msgs::msg::VehicleAngularVelocity::SharedPtr message)
  {
    if (!accept_timestamp(
        angular_velocity_timestamp_, message->timestamp_sample, EventSource::AngularVelocity, message->timestamp))
    {
      return;
    }
    angular_velocity_received_ns_ = steady_now_ns();
    state_.angular_velocity_timestamp_sample_us = message->timestamp_sample;
    std::copy(message->xyz.begin(), message->xyz.end(), state_.angular_velocity_frd.begin());
    angular_velocity_finite_ = finite3(state_.angular_velocity_frd);
    angular_velocity_valid_ = angular_velocity_finite_;
    if (auto * shadow = active_shadow()) {
      if (angular_velocity_valid_) {
        shadow->attitude_sample(
          state_.angular_velocity_frd, message->timestamp_sample, angular_velocity_received_ns_);
      } else {
        shadow->invalidate_attitude(pregme::EsoStatus::NonfiniteInput);
      }
    }
    if (requested_mode_.load() == 1) {
      update_shadow_candidate(angular_velocity_received_ns_);
    }
    if (controller_ && (requested_mode_.load() == 3 || hover_config_.enabled)) {
      tick();
    }
  }

  // 飞行器状态（解锁/导航模式/失效保护），同时也是 PX4 时间基准的锚点：
  // 该通道的时间戳回退被解释为「PX4 时间纪元切换」，会触发全量重置。
  void on_vehicle_status(const px4_msgs::msg::VehicleStatus::SharedPtr message)
  {
#ifdef PREGME_V118_READONLY
    if (!admit_source(vehicle_status_timestamp_, message->timestamp, message->timestamp,
      EventSource::VehicleStatus))
    {
      return;
    }
#endif
    const auto timestamp_result = vehicle_status_timestamp_.observe(message->timestamp);
    if (timestamp_result == pregme::TimestampResult::Regression) {
      start_new_px4_time_epoch(message->timestamp);
    } else if (timestamp_result == pregme::TimestampResult::InvalidZero) {
      pending_timestamp_event_ = true;
      pending_event_source_ = EventSource::VehicleStatus;
      reentry_required_ = true;
      return;
    } else if (!pregme::timestamp_is_new(timestamp_result)) {
      return;
    }

    const auto received_ns = steady_now_ns();
    vehicle_status_received_ns_ = received_ns;
    state_.vehicle_status_timestamp_us = message->timestamp;
    vehicle_status_valid_ = true;
    // 主动模式的两项硬前提：已解锁且处于 Offboard；失效保护另行单列。
    armed_ = message->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    const bool offboard_now =
      message->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    if (offboard_now != offboard_) {
      offboard_since_ns_ = offboard_now ? received_ns : 0;
    }
    offboard_ = offboard_now;
    failsafe_ = message->failsafe;
    // 仿真时钟守卫：比较 ROS 时间与 PX4 时间戳的偏移是否稳定在容差内，
    // 用来确认 SITL 的 use_sim_time 与 PX4 时钟确实对齐。
    simulation_clock_guard_.observe(
      get_clock()->now().nanoseconds(), message->timestamp, received_ns,
      config_.simulation_time_tolerance_ms * 1000000LL);
  }

  // PX4 控制分配器反馈。unallocated_* 表示分配器「没能实现」的推力/力矩
  // 残差；它只用于诊断与影子对比，不参与 ESO 控制。
  // valid 要求：残差有限、推力/力矩设定点均已达成、无电机故障被置位。
  void on_allocator_status(const px4_msgs::msg::ControlAllocatorStatus::SharedPtr message)
  {
    if (!accept_timestamp(
        allocator_timestamp_, message->timestamp, EventSource::AllocatorStatus, message->timestamp))
    {
      return;
    }
    allocator_status_received_ns_ = steady_now_ns();
    state_.allocator_timestamp_us = message->timestamp;
    std::array<float, 3> unallocated_thrust{};
    std::array<float, 3> unallocated_torque{};
    std::copy(
      message->unallocated_thrust.begin(), message->unallocated_thrust.end(),
      unallocated_thrust.begin());
    std::copy(
      message->unallocated_torque.begin(), message->unallocated_torque.end(),
      unallocated_torque.begin());
    unallocated_thrust_ = unallocated_thrust;
    unallocated_torque_ = unallocated_torque;
    allocator_finite_ = finite3(unallocated_thrust) && finite3(unallocated_torque);
    allocator_hardware_valid_ = allocator_finite_ && message->handled_motor_failure_mask == 0U;
#ifdef PREGME_V118_READONLY
    allocator_hardware_valid_ = allocator_hardware_valid_ && message->motor_stop_mask == 0U &&
      !message->actuator_group_preflight_check_active;
#endif
    allocator_status_valid_ = allocator_hardware_valid_ && message->torque_setpoint_achieved &&
      message->thrust_setpoint_achieved;
    constexpr float residual_limit = 0.05F;
    const auto significant = [](const auto & values) {
        return std::any_of(values.begin(), values.end(), [](float x) {
            return std::abs(x) > residual_limit;
          });
      };
    if ((control_active_ || bounded_session_ != 0) && (significant(unallocated_thrust) || significant(unallocated_torque))) {
      if (allocation_bad_since_ns_ == 0) {
        allocation_bad_since_ns_ = allocator_status_received_ns_;
        allocation_bad_since_sample_us_ = message->timestamp;
      }
    } else {
      allocation_bad_since_ns_ = 0;
      allocation_bad_since_sample_us_ = 0;
    }
  }

  // 位置参考设定点（PX4 原生位置控制器的输出）：位置/速度/加速度/yaw 及
  // yaw 角速度。Shadow 及以上模式用它与 ESO 期望轨迹做对比。
  void on_reference(const px4_msgs::msg::VehicleLocalPositionSetpoint::SharedPtr message)
  {
    if (!accept_timestamp(
        reference_timestamp_, message->timestamp, EventSource::Reference, message->timestamp))
    {
      return;
    }
    reference_received_ns_ = steady_now_ns();
    state_.reference_timestamp_us = message->timestamp;
    state_.reference_position_ned = {message->x, message->y, message->z};
    state_.reference_velocity_ned = {message->vx, message->vy, message->vz};
    std::copy(
      message->acceleration.begin(), message->acceleration.end(),
      state_.reference_acceleration_ned.begin());
    state_.reference_yaw_ned = message->yaw;
    state_.reference_yawspeed_ned = message->yawspeed;
    reference_finite_ = finite3(state_.reference_position_ned) &&
      finite3(state_.reference_velocity_ned) && finite3(state_.reference_acceleration_ned) &&
      std::isfinite(state_.reference_yaw_ned) && std::isfinite(state_.reference_yawspeed_ned);
    reference_valid_ = reference_finite_;
  }

  // PX4 原生推力设定点镜像（FRD）。Shadow 模式用它作为 ESO 补偿前的基准；
  // Native 模式不消费，因此对应故障只在 Shadow 及以上模式生效。
  void on_native_thrust(const px4_msgs::msg::VehicleThrustSetpoint::SharedPtr message)
  {
    if (!accept_timestamp(
        native_thrust_timestamp_, message->timestamp_sample, EventSource::NativeThrust, message->timestamp))
    {
      return;
    }
    native_thrust_received_ns_ = steady_now_ns();
    state_.native_thrust_timestamp_sample_us = message->timestamp_sample;
    std::copy(message->xyz.begin(), message->xyz.end(), state_.native_thrust_setpoint_frd.begin());
    native_thrust_finite_ = finite3(state_.native_thrust_setpoint_frd);
    native_thrust_valid_ = native_thrust_finite_;
    native_thrust_publication_us_ = message->timestamp;
    native_thrust_history_.record({state_.native_thrust_setpoint_frd, message->timestamp},
      message->timestamp_sample, native_thrust_received_ns_);
    refresh_native_pair(message->timestamp_sample);
    record_shadow_fallback_pair(message->timestamp_sample);
    if (auto * shadow = active_shadow(); shadow && requested_mode_.load() == 1) {
      if (native_thrust_valid_) {
        shadow->record_thrust(
          state_.native_thrust_setpoint_frd, message->timestamp_sample, native_thrust_received_ns_);
      } else {
        shadow->clear_thrust(pregme::EsoStatus::NonfiniteInput);
      }
    }
  }

  // PX4 原生力矩设定点镜像（FRD），用途同 on_native_thrust。
  void on_native_torque(const px4_msgs::msg::VehicleTorqueSetpoint::SharedPtr message)
  {
    if (!accept_timestamp(
        native_torque_timestamp_, message->timestamp_sample, EventSource::NativeTorque, message->timestamp))
    {
      return;
    }
    native_torque_received_ns_ = steady_now_ns();
    state_.native_torque_timestamp_sample_us = message->timestamp_sample;
    std::copy(message->xyz.begin(), message->xyz.end(), state_.native_torque_setpoint_frd.begin());
    native_torque_finite_ = finite3(state_.native_torque_setpoint_frd);
    native_torque_valid_ = native_torque_finite_;
    native_torque_publication_us_ = message->timestamp;
    native_torque_history_.record({state_.native_torque_setpoint_frd, message->timestamp},
      message->timestamp_sample, native_torque_received_ns_);
    refresh_native_pair(message->timestamp_sample);
    record_shadow_fallback_pair(message->timestamp_sample);
    if (auto * shadow = active_shadow(); shadow && requested_mode_.load() == 1) {
      if (native_torque_valid_) {
        shadow->record_torque(
          state_.native_torque_setpoint_frd, message->timestamp_sample, native_torque_received_ns_);
      } else {
        shadow->clear_torque(pregme::EsoStatus::NonfiniteInput);
      }
    }
  }

  // 只读机载比力诊断（sensor_combined）。位置 ESO 维持速度输入公式，本通道
  // 断流或异常只清除 imu_valid_，不触发任何安全门故障或观测器复位。
  void on_sensor_combined(const px4_msgs::msg::SensorCombined::SharedPtr message)
  {
    if (message->timestamp == 0 ||
      message->accelerometer_timestamp_relative ==
      px4_msgs::msg::SensorCombined::RELATIVE_TIMESTAMP_INVALID)
    {
      imu_valid_ = false;
      return;
    }
    const std::int64_t signed_sample = static_cast<std::int64_t>(message->timestamp) +
      static_cast<std::int64_t>(message->accelerometer_timestamp_relative);
    if (signed_sample <= 0) {
      imu_valid_ = false;
      return;
    }
    const auto sample_us = static_cast<std::uint64_t>(signed_sample);
    const auto stamp_result = imu_timestamp_.observe(sample_us);
    if (stamp_result == pregme::TimestampResult::InvalidZero ||
      stamp_result == pregme::TimestampResult::Regression)
    {
      imu_valid_ = false;
      return;
    }
    if (!pregme::timestamp_is_new(stamp_result)) {
      return;
    }
    if (!finite3(message->accelerometer_m_s2)) {
      imu_valid_ = false;
      return;
    }
    imu_received_ns_ = steady_now_ns();
    imu_sample_us_ = sample_us;
    imu_integral_dt_us_ = message->accelerometer_integral_dt;
    imu_clipping_ = message->accelerometer_clipping;
    imu_specific_force_frd_ = message->accelerometer_m_s2;
    imu_valid_ = true;
  }

  // 把各通道 valid 布尔值打包成 PregmeStatus.validity_flags 位掩码，
  // 便于订阅端一次读取全部通道健康度。
  std::uint32_t validity_flags() const noexcept
  {
    std::uint32_t flags = 0U;
    if (local_valid_) {flags |= eso_interfaces::msg::PregmeStatus::VALID_LOCAL_POSITION;}
    if (attitude_valid_) {flags |= eso_interfaces::msg::PregmeStatus::VALID_ATTITUDE;}
    if (angular_velocity_valid_) {
      flags |= eso_interfaces::msg::PregmeStatus::VALID_ANGULAR_VELOCITY;
    }
    if (vehicle_status_valid_) {flags |= eso_interfaces::msg::PregmeStatus::VALID_VEHICLE_STATUS;}
    if (allocator_status_valid_) {
      flags |= eso_interfaces::msg::PregmeStatus::VALID_ALLOCATOR_STATUS;
    }
    if (reference_valid_) {flags |= eso_interfaces::msg::PregmeStatus::VALID_REFERENCE;}
    if (native_thrust_valid_) {flags |= eso_interfaces::msg::PregmeStatus::VALID_NATIVE_THRUST;}
    if (native_torque_valid_) {flags |= eso_interfaces::msg::PregmeStatus::VALID_NATIVE_TORQUE;}
    return flags;
  }

  // 把故障位掩码翻译成逗号分隔的稳定英文标签，写入状态与事件的 reason 字段。
  // 标签保持英文是为了让日志/脚本按固定字符串匹配，不随本地化变化。
  static void describe_faults(const std::uint32_t faults, std::string & reason)
  {
    reason.clear();
    if (faults == pregme::FaultNone) {
      reason.append("ok");
      return;
    }
    // 惰性拼接：第一个标签不加逗号，后续标签前补逗号。
    const auto add = [&reason](const char * text) {
        if (!reason.empty()) {reason.push_back(',');}
        reason.append(text);
      };
    if (faults & pregme::FaultInvalidMode) {add("invalid_mode");}
    if (faults & pregme::FaultLocalPosition) {add("local_position");}
    if (faults & pregme::FaultAttitude) {add("attitude");}
    if (faults & pregme::FaultAngularVelocity) {add("angular_velocity");}
    if (faults & pregme::FaultVehicleStatus) {add("vehicle_status");}
    if (faults & pregme::FaultAllocatorStatus) {add("allocator_status");}
    if (faults & pregme::FaultTimestamp) {add("timestamp");}
    if (faults & pregme::FaultEstimatorReset) {add("estimator_reset");}
    if (faults & pregme::FaultNonFinite) {add("non_finite");}
    if (faults & pregme::FaultAlgorithmUnavailable) {add("algorithm_unavailable");}
    if (faults & pregme::FaultOutputDisabled) {add("output_disabled");}
    if (faults & pregme::FaultReference) {add("reference");}
    if (faults & pregme::FaultNativeThrust) {add("native_thrust");}
    if (faults & pregme::FaultNativeTorque) {add("native_torque");}
    if (faults & pregme::FaultParameterInvalid) {add("parameter_invalid");}
    if (faults & pregme::FaultPlaceholderParameters) {add("placeholder_parameters");}
    if (faults & pregme::FaultSimulationContext) {add("simulation_context");}
    if (faults & pregme::FaultNotArmed) {add("not_armed");}
    if (faults & pregme::FaultNotOffboard) {add("not_offboard");}
    if (faults & pregme::FaultFailsafe) {add("failsafe");}
    if (faults & pregme::FaultReentryRequired) {add("reentry_required");}
    if (faults & pregme::FaultControlComputation) {add("control_computation");}
    if (faults & pregme::FaultSustainedControlClipping) {add("sustained_control_clipping");}
    if (faults & pregme::FaultObserverTiming) {add("observer_input_timing");}
    if (faults & pregme::FaultGroundAdmission) {add("ground_admission");}
    if (faults & pregme::FaultAttitudeEnvelope) {add("attitude_envelope");}
    if (faults & pregme::FaultTorqueSolve) {add("torque_solve");}
    if (faults & pregme::FaultSustainedAllocationResidual) {add("sustained_allocation_residual");}
  }

  // 周期主循环（默认 50 Hz），每拍执行：
  //   1. 处理重入解除请求；
  //   2. 检查仿真上下文；
  //   3. 汇总输入快照，调用 SafetyGate 裁决（必要时二次评估）；
  //   4. 发布状态、边沿事件，以及（若放行）控制指令。
  void tick()
  {
    const auto requested_mode = requested_mode_.load();
    // 重入锁存只在回到 Native/Shadow 后清除；清一次即消费掉请求。
    if (reentry_clear_requested_ && requested_mode <= static_cast<std::int64_t>(pregme::Mode::Shadow)) {
      reentry_required_ = false;
      reentry_clear_requested_ = false;
    }

    // Shadow 及以上模式会消费参考/原生控制镜像，因此 values_finite 的检查
    // 范围随模式变化；Native 模式不检查这两路。
    const bool full_requested = requested_mode == static_cast<int>(pregme::Mode::FullControl);
    const bool uses_native_inputs = requested_mode != 0 && !full_requested;
    const bool shadow_requested = requested_mode == static_cast<int>(pregme::Mode::Shadow);
    const auto now_ns = steady_now_ns();
#ifdef PREGME_V118_READONLY
    expire_source_times(wall_now_us(), now_ns / 1000);
#endif
    const bool bounded_requested = requested_mode == 2;
    if (shadow_ && (shadow_requested || bounded_requested)) {
      if (allocation_only_) {
        shadow_->reset();
      } else {
        shadow_->expire(now_ns);
      }
    }
    if (!shadow_requested) {
      reset_shadow_candidate(false);
    } else if (allocation_only_) {
      reset_shadow_candidate(true);
    }
    const bool output_requested = enable_control_output_.load();
    if ((!full_requested || !output_requested) && prepared_since_ns_ != 0) {
      if (full_requested && control_active_) {
        reentry_required_ = true;
      }
      reset_full_control();
    }
    const auto fresh = [now_ns](std::int64_t received_ns, std::int64_t timeout_ns) {
        return received_ns > 0 && now_ns - received_ns <= timeout_ns;
      };
    update_hover(now_ns);
    // 仿真上下文 = use_sim_time && 显式放行占位参数 && 仿真时钟近期对齐。
    // 它是占位参数进入主动控制的最后一道环境条件。
    const bool simulation_context_valid = simulation_clock_guard_.valid(
      now_ns, config_.simulation_clock_timeout_ms * 1000000LL,
      use_sim_time_, config_.allow_placeholder_in_sitl);

    // 汇总本拍的完整输入快照交给安全门；安全门本身不访问节点状态。
    pregme::SafetyInputs inputs{};
    inputs.now_ns = now_ns;
    inputs.local_position_received_ns = local_received_ns_;
    inputs.attitude_received_ns = attitude_received_ns_;
    inputs.angular_velocity_received_ns = angular_velocity_received_ns_;
    inputs.vehicle_status_received_ns = vehicle_status_received_ns_;
    inputs.allocator_status_received_ns = allocator_status_received_ns_;
    // In lockstep the allocator runs on torque messages. Native torque stops on
    // entering Offboard, so use its last healthy report until our first pair can
    // wake the allocator. Require fresh reports again within the normal timeout.
    const auto allocator_timeout_ns = config_.allocator_timeout_ms * 1000000LL;
    const bool awaiting_first_pair = !control_active_ && offboard_since_ns_ >= prepared_since_ns_ &&
      now_ns - offboard_since_ns_ <= 2000000000LL;
    const bool awaiting_first_report = control_active_ && first_output_ns_ != 0 &&
      now_ns - first_output_ns_ <= allocator_timeout_ns;
    if (full_requested && prepared_since_ns_ != 0 && offboard_ &&
      (awaiting_first_pair || awaiting_first_report))
    {
      inputs.allocator_status_received_ns = now_ns;
    }
    inputs.reference_received_ns = reference_received_ns_;
    inputs.native_thrust_received_ns = native_thrust_received_ns_;
    inputs.native_torque_received_ns = native_torque_received_ns_;
    inputs.local_position_valid = local_valid_;
    inputs.attitude_valid = attitude_valid_;
    inputs.angular_velocity_valid = angular_velocity_valid_;
    inputs.vehicle_status_valid = vehicle_status_valid_;
    constexpr std::int64_t allocator_fault_duration_ns = 250000000LL;
    const bool sustained_residual = full_requested ?
      (allocation_bad_since_sample_us_ != 0 && state_.allocator_timestamp_us >= allocation_bad_since_sample_us_ &&
      state_.allocator_timestamp_us - allocation_bad_since_sample_us_ >= allocator_fault_duration_ns / 1000) :
      (allocation_bad_since_ns_ != 0 && now_ns - allocation_bad_since_ns_ >= allocator_fault_duration_ns);
    inputs.allocator_status_valid = (full_requested || bounded_requested) ?
      allocator_hardware_valid_ && !sustained_residual : allocator_status_valid_;
    inputs.reference_valid = reference_valid_;
    inputs.native_thrust_valid = native_thrust_valid_;
    inputs.native_torque_valid = native_torque_valid_;
    inputs.timestamp_monotonic = !pending_timestamp_event_ &&
      !any_timestamp_fault(!full_requested, !full_requested && !shadow_requested);
#ifdef PREGME_V118_READONLY
    inputs.timestamp_monotonic = inputs.timestamp_monotonic && clock_ready_ &&
      std::none_of(source_times_.begin(), source_times_.end(),
        [](const SourceSampleTime & t) {return t.rejected;});
#endif
    inputs.estimator_reset = pending_reset_reason_flags_ != pregme::ResetNone;
    inputs.values_finite = local_finite_ && attitude_finite_ && angular_velocity_finite_ &&
      allocator_finite_ && (!uses_native_inputs ||
      ((shadow_requested || reference_finite_) && native_thrust_finite_ && native_torque_finite_));
    inputs.armed = armed_;
    inputs.offboard = offboard_ && (!full_requested ||
      (allocation_only_ &&
      fresh(control_mode_received_ns_, config_.state_timeout_ms * 1000000LL) &&
      fresh(land_received_ns_, 1500000000LL) &&
      prepared_since_ns_ != 0 && (hover_transition_ || now_ns - prepared_since_ns_ >= 1100000000LL)));
    inputs.failsafe = failsafe_;
    inputs.parameters_valid = !full_requested || full_ready_;
    // The complete controller currently has a SITL-only calibration profile.
    inputs.has_placeholder = config_.has_placeholder || full_requested;
    inputs.placeholder_allowed = config_.allow_placeholder_in_sitl;
    inputs.simulation_context_valid = simulation_context_valid;
    if (bounded_requested && bounded_enabled_) {
      inputs.offboard = inputs.offboard && applied_.eligible && fresh(applied_ns_, 150000000LL) &&
        !landed_ && fresh(land_received_ns_, 1500000000LL);
    }
    inputs.reentry_required = reentry_required_;

    const bool algorithm_ready = (full_requested && full_ready_) || (bounded_requested && bounded_enabled_);
    auto decision = gate_.evaluate(requested_mode, output_requested, algorithm_ready, inputs);
    if (full_requested) {
      if (sustained_residual) {
        decision.fault_flags |= pregme::FaultSustainedAllocationResidual;
      }
      const auto clock_us = get_clock()->now().nanoseconds() / 1000;
      const auto land_age_us = clock_us - static_cast<std::int64_t>(land_stamp_us_);
      if (!control_active_ && !hover_transition_ && !(hover_config_.enabled && !landed_ && hover_denial_ == 0) && (!landed_ || !fresh(land_received_ns_, 1500000000LL) ||
        land_stamp_us_ == 0 || land_age_us < -50000 || land_age_us > 1500000))
      {
        decision.fault_flags |= pregme::FaultGroundAdmission;
        decision.active_mode = pregme::Mode::Native;
        decision.publish_control = false;
        decision.inputs_valid = false;
      }
      const bool handing_over = (control_active_ || hover_transition_) && armed_ && offboard_;
      run_full_control(decision, now_ns);
      if (handing_over && !control_active_ && reentry_required_) {
        px4_msgs::msg::VehicleCommand command{};
        command.timestamp = static_cast<std::uint64_t>(clock_us);
        command.command = command.VEHICLE_CMD_NAV_LAND;
        command.target_system = 1;
        command.target_component = 1;
        command.source_system = 1;
        command.source_component = 192;
        command.from_external = true;
        land_request_pub_->publish(command);
      }
    } else if (bounded_requested) {
      run_bounded(decision, now_ns);
    }

    publish_hover();
    describe_faults(decision.fault_flags, fault_reason_);
#ifdef PREGME_V118_READONLY
    if (!clock_ready_) {
      fault_reason_.append(",dds_time_untrusted");
    } else if (std::any_of(source_times_.begin(), source_times_.end(),
      [](const SourceSampleTime & t) {return t.rejected;}))
    {
      fault_reason_.append(",source_time_rejected");
    }
#endif
    if (!full_ready_ || last_status_ns_ == 0 || now_ns - last_status_ns_ >= 1e9 / config_.status_rate_hz ||
      decision.fault_flags != previous_fault_flags_ || decision.active_mode != previous_active_mode_)
    {
      publish_status(decision, simulation_context_valid, now_ns);
      last_status_ns_ = now_ns;
    }
    const bool discrete_event = pending_timestamp_event_ ||
      pending_reset_reason_flags_ != pregme::ResetNone;
    if (discrete_event || decision.fault_flags != previous_fault_flags_ ||
      decision.active_mode != previous_active_mode_)
    {
      publish_event(decision, discrete_event ? pending_event_source_ : EventSource::Gate);
      previous_fault_flags_ = decision.fault_flags;
      previous_active_mode_ = decision.active_mode;
    }

    // 一次性事件标志在发布后清除；复位原因保留在 last_reset_reason_flags_ 里
    // 供后续状态/事件回看。
    pending_timestamp_event_ = false;
    pending_reset_reason_flags_ = pregme::ResetNone;

  }

  void on_applied(const eso_interfaces::msg::PregmeAllocation & message)
  {
    if (message.timestamp <= applied_.timestamp) {return;}
    if (requested_mode_.load() == 2 && message.timestamp_sample <= applied_.timestamp_sample) {return;}
    applied_ns_ = steady_now_ns();
    applied_ = message;
    if (!std::isfinite(message.final_thrust_z) || !finite3(message.final_torque)) {
      applied_.eligible = false;
      if (shadow_ && requested_mode_.load() == 2) {shadow_->reset();}
      return;
    }
    if (controller_) {
      pregme::ControlOutput command{};
      command.thrust_frd = {0.f, 0.f, message.final_thrust_z};
      command.torque_frd = message.final_torque;
      command.valid = true;
      controller_->record_applied(command, message.timestamp);
      if (!shadow_ && shadow_candidate_controller_ && requested_mode_.load() == 1) {
        shadow_candidate_controller_->record_applied(command, message.timestamp);
      }
    }
    native_allocation_history_.record(message, message.timestamp_sample, applied_ns_);
    refresh_native_pair(message.timestamp_sample);
    if (requested_mode_.load() == 2 && shadow_) {
      shadow_->record_thrust({0.f, 0.f, message.final_thrust_z}, message.timestamp_sample, applied_ns_);
      shadow_->record_torque(message.final_torque, message.timestamp_sample, applied_ns_);
    }
  }

  void run_bounded(pregme::SafetyDecision & decision, std::int64_t now_ns)
  {
    const auto reject = [&](std::uint32_t fault) {
        if (bounded_session_ != 0) {reentry_required_ = true;}
        decision.active_mode = pregme::Mode::Native;
        decision.inputs_valid = false;
        decision.publish_control = false;
        decision.fault_flags |= fault;
        if (reentry_required_) {decision.fault_flags |= pregme::FaultReentryRequired;}
      };
    if (!decision.publish_control || !shadow_ || !correction_pub_) {
      if (bounded_enabled_ && enable_control_output_.load() && !decision.publish_control) {
        reentry_required_ = true;
      }
      reject(pregme::FaultNone);
      return;
    }
    const auto & position = shadow_->position();
    const auto & attitude = shadow_->attitude();
    const auto sample = std::min(position.timestamp_sample_us, attitude.timestamp_sample_us);
    const bool missing_ack = bounded_session_ != 0 && applied_.session != bounded_session_ &&
      now_ns - correction_started_ns_ > 150000000LL;
    if (missing_ack || !position.update.integrated || !attitude.update.integrated || sample == 0 ||
      (applied_.timestamp > sample && applied_.timestamp - sample > 120000) ||
      (bounded_session_ != 0 && applied_.session == bounded_session_ && !applied_.accepting))
    {
      reject(pregme::FaultControlComputation);
      return;
    }
    const auto raw = pregme::bounded_correction(calibration_, state_.attitude_wxyz,
      position.update.estimate.disturbance_hat, attitude.update.estimate.disturbance_hat, bounded_gain_);
    if (!raw) {
      reject(pregme::FaultControlComputation);
      return;
    }
    constexpr std::array<float, 4> limits{0.012f, 0.012f, 0.010f, 0.035f};
    auto delta = *raw;
    bool clipped = false;
    for (std::size_t i = 0; i < delta.size(); ++i) {
      delta[i] = std::clamp(delta[i], -limits[i], limits[i]);
      clipped |= delta[i] != (*raw)[i];
    }
    if (!clipped) {clipping_since_ns_ = 0;}
    if (clipped && clipping_since_ns_ == 0) {clipping_since_ns_ = now_ns;}
    if (clipped && now_ns - clipping_since_ns_ >= 500000000LL) {
      reject(pregme::FaultControlComputation);
      return;
    }
    if (bounded_session_ == 0) {
      bounded_session_ = applied_.timestamp;
      correction_started_ns_ = now_ns;
    }
    if (applied_.session != bounded_session_ || !applied_.accepting) {
      decision.active_mode = pregme::Mode::Native;
    }
    eso_interfaces::msg::PregmeCorrection correction{};
    correction.timestamp = applied_.timestamp;
    correction.timestamp_sample = sample;
    correction.session = bounded_session_;
    correction.torque_delta = {delta[0], delta[1], delta[2]};
    correction.thrust_z_delta = delta[3];
    correction_pub_->publish(correction);
  }

  void reset_full_control()
  {
    if (controller_) {
      controller_->reset();
    }
    hover_transition_ = false;
    hover_admission_.reset();
    hover_denial_ = pregme::HoverSettling;
    hover_last_observed_us_ = 0;
    prepared_since_ns_ = 0;
    last_controller_sample_us_ = 0;
    allocation_bad_since_ns_ = 0;
    allocation_bad_since_sample_us_ = 0;
    first_output_ns_ = 0;
    control_active_ = false;
    last_output_ = {};
    full_result_ = {};
  }

  void publish_limits(std::uint64_t sample_us, bool sent)
  {
    if (limits_pub_->get_subscription_count() == 0) {
      return;
    }
    eso_interfaces::msg::FullControlLimits msg;
    msg.timestamp_sample = sample_us;
    msg.force_ned_n = full_result_.force_ned_n;
    msg.torque_frd_nm = full_result_.torque_frd_nm;
    msg.raw = full_result_.limits.raw;
    const auto & command = full_result_.command;
    msg.candidate = {command.torque_frd[0], command.torque_frd[1], command.torque_frd[2],
      -command.thrust_frd[2]};
    msg.flags = full_result_.limits.flags;
    msg.sustained = full_result_.limits.sustained;
    msg.sent = sent;
    limits_pub_->publish(msg);
  }

  void publish_trace_v2(
    std::uint8_t mode, std::uint64_t sample_us, const pregme::FullControlResult & res,
    bool candidate_valid, bool sent, std::int64_t now_ns)
  {
    if (trace_v2_pub_->get_subscription_count() == 0) {
      return;
    }
    eso_interfaces::msg::FullControlTraceV2 msg{};
    msg.timestamp = static_cast<std::uint64_t>(get_clock()->now().nanoseconds() / 1000);
    msg.timestamp_sample = sample_us;
    msg.mode = mode;
    msg.candidate_valid = candidate_valid;
    msg.sent = sent;
    msg.dt_s = res.dt_s;
    msg.elapsed_s = res.elapsed_s;
    const auto & s = candidate_valid ? res.aligned_state : state_;
    msg.position_sample = s.local_position_timestamp_sample_us;
    msg.attitude_sample = s.attitude_timestamp_sample_us;
    for (std::size_t i = 0; i < 3; ++i) {
      msg.position_ned_m[i] = s.position_ned[i];
      msg.velocity_ned_m_s[i] = s.velocity_ned[i];
      msg.angular_velocity_frd_rad_s[i] = s.angular_velocity_frd[i];
    }
    for (std::size_t i = 0; i < 4; ++i) {
      msg.attitude_wxyz[i] = s.attitude_wxyz[i];
    }
    msg.reference_timestamp = res.reference.timestamp_us;
    msg.reference_position_ned_m = res.reference.position_ned_m;
    msg.reference_velocity_ned_m_s = res.reference.velocity_ned_m_s;
    msg.reference_acceleration_ned_m_s2 = res.reference.acceleration_ned_m_s2;
    msg.reference_yaw_ned_rad = res.reference.yaw_ned_rad;
    msg.reference_yawspeed_ned_rad_s = res.reference.yawspeed_ned_rad_s;

    const auto & p = res.position_pairing;
    msg.position_eso_status = static_cast<std::uint8_t>(p.estimate.status);
    msg.position_eso_valid = p.estimate.valid;
    msg.position_eso_integrated = p.estimate.integrated;
    if (p.measurement_us != 0) {
      msg.position_sample = p.measurement_us;
    }
    msg.position_orientation_sample = p.orientation_us;
    msg.position_input_first = p.input_first_us;
    msg.position_input_last = p.input_last_us;
    msg.position_eso_dt_s = p.dt_s;
    msg.position_eso_h_ned_m_s = p.estimate.estimate.h;
    msg.position_eso_innovation_ned_m_s = p.estimate.estimate.innovation;
    msg.position_disturbance_ned_m_s2 = p.estimate.estimate.disturbance_hat;

    const auto & a = res.attitude_pairing;
    msg.attitude_eso_status = static_cast<std::uint8_t>(a.estimate.status);
    msg.attitude_eso_valid = a.estimate.valid;
    msg.attitude_eso_integrated = a.estimate.integrated;
    msg.attitude_input_first = a.input_first_us;
    msg.attitude_input_last = a.input_last_us;
    msg.attitude_eso_dt_s = a.dt_s;
    msg.attitude_eso_h_frd_rad_s = a.estimate.estimate.h;
    msg.attitude_eso_innovation_frd_rad_s = a.estimate.estimate.innovation;
    msg.attitude_disturbance_frd_rad_s2 = a.estimate.estimate.disturbance_hat;

    msg.position_error_ned_m = res.position_error;
    msg.velocity_error_ned_m_s = res.velocity_error;
    msg.position_envelope_m = res.position_envelope;
    msg.position_envelope_margin_m = res.position_margin;
    msg.position_beta0_m = res.position_beta0;
    msg.position_beta_dot0_m_s = res.position_beta_dot0;
    msg.position_beta_m = res.position_beta;
    msg.position_beta_dot_m_s = res.position_beta_dot;
    msg.position_beta_ddot_m_s2 = res.position_beta_ddot;
    msg.position_sliding_ned_m_s = res.position_sliding;

    msg.desired_quaternion_wxyz = res.desired_quaternion_wxyz;
    msg.desired_omega_frd_rad_s = res.desired_omega;
    msg.desired_omega_dot_frd_rad_s2 = res.desired_omega_dot;
    msg.attitude_error_qv = res.attitude_error_qv;
    msg.attitude_error_qv_dot_per_s = res.attitude_error_qv_dot;
    msg.attitude_envelope = res.attitude_envelope;
    msg.attitude_envelope_margin = res.attitude_margin;
    msg.attitude_beta0 = res.attitude_beta0;
    msg.attitude_beta_dot0_per_s = res.attitude_beta_dot0;
    msg.attitude_beta = res.attitude_beta;
    msg.attitude_beta_dot_per_s = res.attitude_beta_dot;
    msg.attitude_beta_ddot_per_s2 = res.attitude_beta_ddot;
    msg.attitude_sliding_per_s = res.attitude_sliding;

    msg.force_ned_n = res.force_ned_n;
    msg.torque_frd_nm = res.torque_frd_nm;
    msg.previous_wrench = {
      res.previous_command.torque_frd[0], res.previous_command.torque_frd[1],
      res.previous_command.torque_frd[2], -res.previous_command.thrust_frd[2]};
    msg.raw_wrench = res.limits.raw;
    msg.candidate_wrench = {
      res.command.torque_frd[0], res.command.torque_frd[1],
      res.command.torque_frd[2], -res.command.thrust_frd[2]};
    msg.limit_flags = res.limits.flags;
    msg.sustained_clip_flags = res.limits.sustained;
    msg.fault_flags = res.failure_fault;

    const bool imu_fresh = imu_valid_ && imu_received_ns_ > 0 &&
      now_ns - imu_received_ns_ <= config_.state_timeout_ms * 1000000LL;
    msg.imu_valid = imu_fresh;
    msg.imu_sample = imu_fresh ? imu_sample_us_ : 0;
    msg.imu_integral_dt_us = imu_fresh ? imu_integral_dt_us_ : 0;
    msg.imu_clipping = imu_fresh ? imu_clipping_ : 0;
    msg.imu_specific_force_frd_m_s2 = imu_fresh ?
      imu_specific_force_frd_ : std::array<float, 3>{};
    trace_v2_pub_->publish(msg);
  }

  void record_shadow_fallback_pair(std::uint64_t sample)
  {
    if (shadow_ || !shadow_candidate_controller_ || requested_mode_.load() != 1) {
      return;
    }
    const auto * t = native_thrust_history_.aligned(sample, 0);
    const auto * q = native_torque_history_.aligned(sample, 0);
    if (!t || !q || !finite3(t->value.xyz) || !finite3(q->value.xyz)) {
      return;
    }
    pregme::ControlOutput native{t->value.xyz, q->value.xyz, true};
    shadow_candidate_controller_->record_applied(native, sample);
  }

  void reset_shadow_candidate(bool reset_fallback_observers)
  {
    if (shadow_candidate_controller_) {
      shadow_candidate_controller_->reset_tracking();
      if (reset_fallback_observers && !shadow_) {
        shadow_candidate_controller_->reset_observers();
        shadow_fallback_obs_ = {};
      }
    }
    shadow_candidate_valid_ = false;
    shadow_candidate_result_ = {};
    last_shadow_candidate_sample_us_ = 0;
  }

  void update_shadow_candidate(std::int64_t now_ns)
  {
    if (!shadow_candidate_controller_ || allocation_only_) {
      reset_shadow_candidate(false);
      return;
    }
    const auto sample_us = state_.angular_velocity_timestamp_sample_us;
    if (sample_us == 0 || sample_us == last_shadow_candidate_sample_us_) {
      return;
    }
    last_shadow_candidate_sample_us_ = sample_us;

    const auto timeout_ns = config_.state_timeout_ms * 1000000LL;
    const auto recent = [now_ns, timeout_ns](std::int64_t received_ns) {
        return received_ns > 0 && now_ns - received_ns <= timeout_ns;
      };

    pregme::ObserverPairing pos_obs{};
    pregme::ObserverPairing att_obs{};
    if (auto * shadow = active_shadow()) {
      shadow->expire(now_ns);
      const auto & p = shadow->position();
      const auto & a = shadow->attitude();
      pos_obs = {
        p.update, p.timestamp_sample_us, p.orientation_sample_us,
        p.actuation_sample_us, p.actuation_sample_us, p.dt_s};
      att_obs = {
        a.update, a.timestamp_sample_us, 0,
        a.actuation_sample_us, a.actuation_sample_us, a.dt_s};
    } else if (local_valid_ && attitude_valid_ && angular_velocity_valid_ &&
      recent(local_received_ns_) && recent(attitude_received_ns_) &&
      recent(angular_velocity_received_ns_) && !any_timestamp_fault(true, false) &&
      pending_reset_reason_flags_ == pregme::ResetNone)
    {
      if (!shadow_candidate_controller_->observe(state_, shadow_fallback_obs_)) {
        shadow_candidate_controller_->reset_observers();
        shadow_fallback_obs_ = {};
        ++shadow_fallback_fault_count_;
      } else {
        shadow_fallback_update_count_ +=
          static_cast<std::uint32_t>(shadow_fallback_obs_.position_pairing.estimate.integrated) +
          static_cast<std::uint32_t>(shadow_fallback_obs_.attitude_pairing.estimate.integrated);
      }
      pos_obs = shadow_fallback_obs_.position_pairing;
      att_obs = shadow_fallback_obs_.attitude_pairing;
    }

    const bool state_ok = local_valid_ && attitude_valid_ && angular_velocity_valid_ &&
      recent(local_received_ns_) && recent(attitude_received_ns_) &&
      recent(angular_velocity_received_ns_) && !any_timestamp_fault(true, false) &&
      pending_reset_reason_flags_ == pregme::ResetNone;
    const bool ref_ok = reference_valid_ && !reference_timestamp_.fault_latched() &&
      recent(reference_received_ns_) && state_.reference_timestamp_us != 0;

    if (!state_ok || !ref_ok || !pos_obs.estimate.valid || !att_obs.estimate.valid) {
      shadow_candidate_controller_->reset_tracking();
      shadow_candidate_valid_ = false;
      shadow_candidate_result_ = {};
      shadow_candidate_result_.position_pairing = pos_obs;
      shadow_candidate_result_.attitude_pairing = att_obs;
      if (!ref_ok) {
        shadow_candidate_result_.failure_fault |= pregme::FaultReference;
      }
      if (!pos_obs.estimate.valid || !att_obs.estimate.valid) {
        shadow_candidate_result_.failure_fault |= pregme::FaultObserverTiming;
      }
      publish_trace_v2(
        eso_interfaces::msg::FullControlTraceV2::MODE_SHADOW, sample_us,
        shadow_candidate_result_, false, false, now_ns);
      return;
    }

    pregme::PositionReference ref{};
    for (std::size_t i = 0; i < 3; ++i) {
      ref.position_ned_m[i] = state_.reference_position_ned[i];
      ref.velocity_ned_m_s[i] = state_.reference_velocity_ned[i];
      ref.acceleration_ned_m_s2[i] = state_.reference_acceleration_ned[i];
    }
    ref.yaw_ned_rad = state_.reference_yaw_ned;
    ref.yawspeed_ned_rad_s = state_.reference_yawspeed_ned;
    ref.timestamp_us = state_.reference_timestamp_us;

    shadow_candidate_valid_ = shadow_candidate_controller_->evaluate_candidate(
      state_, ref, pos_obs, att_obs, shadow_candidate_result_);
    publish_trace_v2(
      eso_interfaces::msg::FullControlTraceV2::MODE_SHADOW, sample_us,
      shadow_candidate_result_, shadow_candidate_valid_, false, now_ns);
  }

  void publish_pairing(std::uint64_t stamp, bool sent)
  {
    eso_interfaces::msg::FullControlPairing msg{};
    const auto & p = full_result_.position_pairing;
    const auto & a = full_result_.attitude_pairing;
    msg.timestamp_sample = stamp;
    msg.position_sample = p.measurement_us;
    msg.position_orientation_sample = p.orientation_us;
    msg.position_input_first = p.input_first_us;
    msg.position_input_last = p.input_last_us;
    msg.attitude_sample = a.measurement_us;
    msg.attitude_input_first = a.input_first_us;
    msg.attitude_input_last = a.input_last_us;
    msg.position_dt_s = p.dt_s;
    msg.attitude_dt_s = a.dt_s;
    msg.position_valid = p.estimate.valid;
    msg.attitude_valid = a.estimate.valid;
    msg.position_integrated = p.estimate.integrated;
    msg.attitude_integrated = a.estimate.integrated;
    msg.sent = sent;
    pairing_pub_->publish(msg);
  }

  template<typename T>
  static double norm3(const T & v) {
    return std::sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
  }
  template<typename T>
  static double maxabs3(const T & v) {
    return std::max({std::abs(v[0]), std::abs(v[1]), std::abs(v[2])});
  }

  void refresh_native_pair(std::uint64_t sample)
  {
    if (!hover_config_.enabled || (!native_control_ && !hover_transition_) || control_active_ ||
      sample <= native_pair_sample_us_) {return;}
    const auto * t = native_thrust_history_.aligned(sample, 0);
    const auto * q = native_torque_history_.aligned(sample, 0);
    const auto * a = native_allocation_history_.aligned(sample, 0);
    if (!t || !q || !a || t->value.publication != q->value.publication ||
      !finite3(t->value.xyz) || !finite3(q->value.xyz) ||
      !std::isfinite(a->value.final_thrust_z) || !finite3(a->value.final_torque) ||
      std::abs(t->value.xyz[2] - a->value.final_thrust_z) > 2e-6 ||
      std::abs(t->value.xyz[0]) > 1e-6 || std::abs(t->value.xyz[1]) > 1e-6) {return;}
    for (unsigned i = 0; i < 3; ++i) {
      if (std::abs(q->value.xyz[i] - a->value.final_torque[i]) > 2e-6) {return;}
    }
    native_pair_ = {t->value.xyz, q->value.xyz, true};
    native_pair_sample_us_ = sample;
    native_pair_publication_us_ = q->value.publication;
    native_pair_allocation_us_ = a->value.timestamp;
    native_pair_received_ns_ = std::min({t->receipt, q->receipt, a->receipt});
  }

  bool native_pair_fresh(std::uint64_t now, std::int64_t receipt) const
  {
    const auto recent = [&](std::uint64_t t) {
        return t && t <= now && now-t <= hover_config_.max_age_us;
      };
    return native_pair_.valid && native_thrust_valid_ && native_torque_valid_ &&
      std::isfinite(applied_.final_thrust_z) && finite3(applied_.final_torque) &&
      !native_thrust_timestamp_.fault_latched() && !native_torque_timestamp_.fault_latched() &&
      recent(native_pair_sample_us_) &&
      recent(native_pair_publication_us_) && recent(native_pair_allocation_us_) &&
      native_pair_received_ns_ > 0 && receipt - native_pair_received_ns_ <=
      static_cast<std::int64_t>(hover_config_.max_age_us * 1000);
  }

  void update_hover(std::int64_t now_ns)
  {
    if (!hover_config_.enabled || !controller_ || control_active_ || (hover_transition_ && allocation_only_)) {return;}
    const auto now = static_cast<std::uint64_t>(get_clock()->now().nanoseconds() / 1000);
    const auto recent = [&](std::uint64_t t, std::int64_t receipt, std::uint64_t age) {
        return t && t <= now && now-t <= age && receipt > 0 &&
          now_ns-receipt <= static_cast<std::int64_t>(age*1000);
      };
    pregme::HoverAdmissionInputs in{};
    in.sample_us = state_.angular_velocity_timestamp_sample_us;
    in.native_control = native_control_ && armed_ && offboard_ && !landed_ && !failsafe_ &&
      recent(control_mode_stamp_us_, control_mode_received_ns_, 800000) &&
      recent(land_stamp_us_, land_received_ns_, 1500000);
    in.fresh = recent(state_.local_position_timestamp_sample_us, local_received_ns_, hover_config_.max_age_us) &&
      recent(state_.attitude_timestamp_sample_us, attitude_received_ns_, hover_config_.max_age_us) &&
      recent(in.sample_us, angular_velocity_received_ns_, hover_config_.max_age_us) &&
      recent(state_.reference_timestamp_us, reference_received_ns_, hover_config_.max_age_us) &&
      recent(state_.allocator_timestamp_us, allocator_status_received_ns_, hover_config_.max_age_us);
    in.paired = native_pair_fresh(now, now_ns) && allocator_hardware_valid_ &&
      maxabs3(unallocated_thrust_) <= .05 && maxabs3(unallocated_torque_) <= .05;
    std::array<double, 3> error{};
    for (unsigned i=0; i<3; ++i) {error[i] = state_.position_ned[i] - state_.reference_position_ned[i];}
    in.reference_error = norm3(error);
    const auto & q = state_.attitude_wxyz;
    const double yaw = std::atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]));
    in.reference_valid = reference_valid_ && !reference_timestamp_.fault_latched() && norm3(state_.reference_velocity_ned) <= .05 &&
      norm3(state_.reference_acceleration_ned) <= .1 && std::abs(state_.reference_yawspeed_ned) <= .05 &&
      std::abs(std::remainder(yaw-state_.reference_yaw_ned, 6.283185307179586)) <= .15;
    in.speed = norm3(state_.velocity_ned);
    in.rate = norm3(state_.angular_velocity_frd);
    in.tilt = std::acos(std::clamp(1.0-2.0*(q[1]*q[1]+q[2]*q[2]), -1.0, 1.0));
    if (in.native_control && in.fresh && local_valid_ && attitude_valid_ && angular_velocity_valid_ &&
      !pending_timestamp_event_ && pending_reset_reason_flags_ == pregme::ResetNone) {
      if (in.sample_us != hover_last_observed_us_) {
        hover_last_observed_us_ = in.sample_us;
        if (!controller_->observe(state_, hover_observation_)) {controller_->reset_observers();}
      }
    } else {
      controller_->reset_observers();
      hover_observation_ = {};
    }
    in.observers_valid = hover_observation_.position_pairing.estimate.valid &&
      hover_observation_.attitude_pairing.estimate.valid;
    in.position_innovation = maxabs3(hover_observation_.position_pairing.estimate.estimate.innovation);
    in.attitude_innovation = maxabs3(hover_observation_.attitude_pairing.estimate.estimate.innovation);
    hover_denial_ = hover_admission_.update(in);
  }

  void publish_hover()
  {
    if (!hover_config_.enabled) {return;}
    eso_interfaces::msg::HoverHandover m{};
    m.timestamp = static_cast<std::uint64_t>(get_clock()->now().nanoseconds()/1000);
    m.timestamp_sample = state_.angular_velocity_timestamp_sample_us;
    m.phase = reentry_required_ ? 5 : control_active_ ? 3 : hover_transition_ ? 2 :
      hover_denial_ == 0 ? 1 : requested_mode_.load() == 3 ? 4 : 0;
    m.denial_flags = hover_denial_;
    m.converged_since = hover_admission_.since_us();
    const auto & p = hover_observation_.position_pairing;
    const auto & a = hover_observation_.attitude_pairing;
    m.position_sample = p.measurement_us; m.attitude_sample = a.measurement_us;
    m.position_valid = p.estimate.valid; m.attitude_valid = a.estimate.valid;
    m.position_innovation = p.estimate.estimate.innovation;
    m.attitude_innovation = a.estimate.estimate.innovation;
    m.native_sample = native_pair_sample_us_;
    m.native_publication = native_pair_publication_us_;
    m.allocation_timestamp = native_pair_allocation_us_;
    m.native_command = {native_pair_.torque_frd[0],native_pair_.torque_frd[1],
      native_pair_.torque_frd[2],-native_pair_.thrust_frd[2]};
    m.reference_position = hover_reference_.position_ned_m;
    m.reference_yaw = hover_reference_.yaw_ned_rad;
    m.admission_timestamp = hover_admitted_us_;
    m.first_heartbeat = hover_first_heartbeat_us_; m.first_output = hover_first_output_us_;
    hover_pub_->publish(m);
  }

  void run_full_control(pregme::SafetyDecision & decision, std::int64_t now_ns)
  {
    if (hover_config_.enabled && !landed_ && !control_active_) {
      const auto clock_us = static_cast<std::uint64_t>(get_clock()->now().nanoseconds() / 1000);
      if (!hover_transition_) {
        // No heartbeat or wrench leaves this node before both the ordinary gate
        // and the independent hover gate have admitted the request.
        const auto other_faults = decision.fault_flags & ~pregme::FaultNotOffboard;
        if (!enable_control_output_.load() || other_faults || hover_denial_) {return;}
        hover_reference_ = {};
        for (unsigned i = 0; i < 3; ++i) {
          hover_reference_.position_ned_m[i] = state_.reference_position_ned[i];
        }
        hover_reference_.yaw_ned_rad = state_.reference_yaw_ned;
        // Validate the seed's amplitude/headroom and warmed observer ages before
        // the first heartbeat; refresh the seed again after ownership confirms.
        if (!controller_->initialize_hover(hover_reference_, native_pair_, native_pair_publication_us_, clock_us)) {
          hover_denial_ |= pregme::HoverNativePair;
          return;
        }
        hover_admitted_us_ = clock_us;
        hover_first_output_us_ = 0;
        hover_first_heartbeat_us_ = clock_us;
        hover_last_heartbeat_us_ = clock_us;
        hover_transition_ = true;
        prepared_since_ns_ = now_ns;
        publish_offboard();
        return;
      }
      // Once the heartbeat changes ownership, stale feedback is a fault, not a
      // reason to send an uninitialized wrench. The caller requests native land.
      if (clock_us < hover_admitted_us_ ||
        clock_us - hover_admitted_us_ > 750000 ||
        (native_control_ && hover_denial_ != 0) ||
        !native_pair_fresh(clock_us, now_ns) ||
        (decision.fault_flags & ~pregme::FaultNotOffboard)) {
        reentry_required_ = true;
        decision.publish_control = false;
        decision.active_mode = pregme::Mode::Native;
        decision.inputs_valid = false;
        decision.fault_flags |= pregme::FaultGroundAdmission | pregme::FaultReentryRequired;
        reset_full_control();
        return;
      }
      if (!allocation_only_ || !decision.publish_control) {
        if (clock_us - hover_last_heartbeat_us_ >= 50000) {
          publish_offboard();
          hover_last_heartbeat_us_ = clock_us;
        }
        return;
      }
      // Drain one control period of in-flight native DDS halves after the mode
      // acknowledgement. No wrench is sent during this bounded receive window.
      if (clock_us < control_mode_stamp_us_ + 12000) {
        decision.publish_control = false;
        decision.active_mode = pregme::Mode::Native;
        return;
      }
      if (!controller_->initialize_hover(hover_reference_, native_pair_, native_pair_publication_us_, clock_us)) {
        reentry_required_ = true;
        decision.publish_control = false;
        decision.active_mode = pregme::Mode::Native;
        decision.inputs_valid = false;
        decision.fault_flags |= pregme::FaultControlComputation | pregme::FaultReentryRequired;
        reset_full_control();
        return;
      }
    }
    constexpr std::uint32_t awaiting_px4 = pregme::FaultNotArmed | pregme::FaultNotOffboard;
    if (!decision.publish_control) {
      if (!control_active_ && (decision.fault_flags & ~awaiting_px4) == pregme::FaultNone) {
        if (prepared_since_ns_ == 0) {
          prepared_since_ns_ = now_ns;
        }
        publish_offboard();
        return;
      }
      if (prepared_since_ns_ == 0) {
        return;
      }
      reentry_required_ = true;
      decision.fault_flags |= pregme::FaultReentryRequired;
      reset_full_control();
      return;
    }

    const auto sample_us = state_.angular_velocity_timestamp_sample_us;
    if (sample_us == last_controller_sample_us_) {
      return;
    }
    const bool computed = controller_->step({state_, landed_, static_cast<std::uint64_t>(get_clock()->now().nanoseconds() / 1000)}, full_result_);
    full_eso_update_count_ +=
      static_cast<std::uint32_t>(full_result_.position_pairing.estimate.integrated) +
      static_cast<std::uint32_t>(full_result_.attitude_pairing.estimate.integrated);
    publish_pairing(sample_us, computed && decision.publish_control && full_result_.command.valid);
    if (!computed) {
      if ((full_result_.failure_fault & pregme::FaultObserverTiming) != 0U) {
        ++full_eso_fault_count_;
      }
      RCLCPP_WARN(
        get_logger(), "PreGME rejected a control sample (%s); stopping Offboard output",
        full_result_.failure_stage);
      reentry_required_ = true;
      decision.active_mode = pregme::Mode::Native;
      decision.inputs_valid = false;
      decision.publish_control = false;
      decision.fault_flags |= full_result_.failure_fault | pregme::FaultReentryRequired;
      if (full_result_.limits.sustained != 0) {
        publish_limits(sample_us, false);
      }
      publish_trace_v2(
        eso_interfaces::msg::FullControlTraceV2::MODE_FULL_CONTROL, sample_us,
        full_result_, false, false, now_ns);
      reset_full_control();
      return;
    }
    const auto & output = full_result_.command;
    if (decision.publish_control && output.valid) {
      publish_control(output);
      controller_->commit(output);
      publish_limits(sample_us, true);
      if (trace_pub_->get_subscription_count() > 0) {
        eso_interfaces::msg::FullControlTrace trace;
        trace.timestamp_sample = sample_us;
        trace.position_sliding_ned_m_s = full_result_.position_sliding;
        trace.attitude_sliding_per_s = full_result_.attitude_sliding;
        trace.position_disturbance_ned_m_s2 = full_result_.position_disturbance;
        trace.attitude_disturbance_frd_rad_s2 = full_result_.attitude_disturbance;
        trace_pub_->publish(trace);
      }
      publish_trace_v2(
        eso_interfaces::msg::FullControlTraceV2::MODE_FULL_CONTROL, sample_us,
        full_result_, true, true, now_ns);
      last_controller_sample_us_ = sample_us;
      if (!control_active_) {
        first_output_ns_ = now_ns;
        if (hover_transition_) {hover_first_output_us_ = static_cast<std::uint64_t>(get_clock()->now().nanoseconds() / 1000);}
        control_active_ = true;
      }
    }
  }

  // 填充并发布 PreGmeStatus。复用成员消息对象以避免每拍重新分配；
  // 所有字段每拍都会被覆盖，不存在跨拍残留。
  void publish_status(
    const pregme::SafetyDecision & decision, const bool simulation_context_valid,
    const std::int64_t now_ns)
  {
    auto & message = status_message_;
    message.timestamp = static_cast<std::uint64_t>(get_clock()->now().nanoseconds() / 1000);
    message.timestamp_sample = state_.local_position_timestamp_sample_us;
    message.local_position_timestamp_sample = state_.local_position_timestamp_sample_us;
    message.attitude_timestamp_sample = state_.attitude_timestamp_sample_us;
    message.angular_velocity_timestamp_sample = state_.angular_velocity_timestamp_sample_us;
    message.vehicle_status_timestamp = state_.vehicle_status_timestamp_us;
    message.allocator_timestamp = state_.allocator_timestamp_us;
    message.reference_timestamp = state_.reference_timestamp_us;
    message.native_thrust_timestamp_sample = state_.native_thrust_timestamp_sample_us;
    message.native_torque_timestamp_sample = state_.native_torque_timestamp_sample_us;
    message.requested_mode = static_cast<std::uint8_t>(decision.requested_mode);
    message.active_mode = static_cast<std::uint8_t>(decision.active_mode);
    message.algorithm_ready = decision.requested_mode == pregme::Mode::BoundedCompensation ? bounded_enabled_ : full_ready_;
    message.input_valid = decision.inputs_valid;
    message.output_enabled = decision.publish_control;
    message.has_placeholder = config_.has_placeholder ||
      (decision.requested_mode == pregme::Mode::FullControl && full_ready_);
    message.simulation_context_valid = simulation_context_valid;
    message.validity_flags = validity_flags();
    message.fault_flags = decision.fault_flags;
    message.reset_count = reset_count_;
    message.reset_reason_flags = last_reset_reason_flags_;
    message.reason = fault_reason_;
    message.position_ned = state_.position_ned;
    message.velocity_ned = state_.velocity_ned;
    message.attitude_wxyz = state_.attitude_wxyz;
    message.angular_velocity_frd = state_.angular_velocity_frd;
    message.reference_position_ned = state_.reference_position_ned;
    message.reference_velocity_ned = state_.reference_velocity_ned;
    message.reference_acceleration_ned = state_.reference_acceleration_ned;
    message.reference_yaw_ned = state_.reference_yaw_ned;
    message.reference_yawspeed_ned = state_.reference_yawspeed_ned;
    message.native_thrust_setpoint_frd = state_.native_thrust_setpoint_frd;
    message.native_torque_setpoint_frd = state_.native_torque_setpoint_frd;
    message.thrust_setpoint_frd = last_output_.thrust_frd;
    message.torque_setpoint_frd = last_output_.torque_frd;
    if (bounded_enabled_ && decision.requested_mode != pregme::Mode::FullControl) {
      message.torque_setpoint_frd = applied_.final_torque;
      message.thrust_setpoint_frd = {0.f, 0.f, applied_.final_thrust_z};
    }
    message.offboard_preparing = prepared_since_ns_ != 0 && !control_active_;
    message.unallocated_thrust_frd = unallocated_thrust_;
    message.unallocated_torque_frd = unallocated_torque_;
    if (control_active_) {
      const auto & reference = full_result_.reference;
      message.reference_timestamp = reference.timestamp_us;
      message.reference_yaw_ned = static_cast<float>(reference.yaw_ned_rad);
      message.reference_yawspeed_ned = static_cast<float>(reference.yawspeed_ned_rad_s);
    }
    const bool use_shadow_candidate =
      decision.active_mode == pregme::Mode::Shadow && shadow_candidate_valid_;
    const auto & demand_source = use_shadow_candidate ? shadow_candidate_result_ : full_result_;
    for (std::size_t axis = 0; axis < 3; ++axis) {
      if (control_active_) {
        message.reference_position_ned[axis] = full_result_.reference.position_ned_m[axis];
        message.reference_velocity_ned[axis] = full_result_.reference.velocity_ned_m_s[axis];
        message.reference_acceleration_ned[axis] = full_result_.reference.acceleration_ned_m_s2[axis];
      }
      message.position_envelope_margin_m[axis] = demand_source.position_margin[axis];
      message.attitude_envelope_margin[axis] = demand_source.attitude_margin[axis];
      message.thrust_demand_ned_n[axis] = demand_source.force_ned_n[axis];
      message.torque_demand_frd_nm[axis] = demand_source.torque_frd_nm[axis];
    }
    const auto floats = [](const pregme::Vector3d & values) {
        return std::array<float, 3>{
          static_cast<float>(values[0]), static_cast<float>(values[1]),
          static_cast<float>(values[2])};
      };
    const auto * shadow = active_shadow();
    if (shadow) {
      const auto position = shadow->position();
      const auto attitude = shadow->attitude();
      message.position_eso_h_v_ned_m_s = floats(position.update.estimate.h);
      message.position_eso_innovation_ned_m_s = floats(position.update.estimate.innovation);
      message.position_eso_disturbance_hat_ned_m_s2 = floats(position.update.estimate.disturbance_hat);
      message.position_eso_status = static_cast<std::uint8_t>(position.update.status);
      message.position_eso_timestamp_sample = position.timestamp_sample_us;
      message.position_eso_dt_s = position.dt_s;
      message.position_eso_thrust_timestamp_sample = position.actuation_sample_us;
      message.position_eso_attitude_timestamp_sample = position.orientation_sample_us;
      message.attitude_eso_h_omega_frd_rad_s = floats(attitude.update.estimate.h);
      message.attitude_eso_innovation_frd_rad_s = floats(attitude.update.estimate.innovation);
      message.attitude_eso_disturbance_hat_frd_rad_s2 = floats(
        attitude.update.estimate.disturbance_hat);
      message.attitude_eso_status = static_cast<std::uint8_t>(attitude.update.status);
      message.attitude_eso_timestamp_sample = attitude.timestamp_sample_us;
      message.attitude_eso_dt_s = attitude.dt_s;
      message.attitude_eso_torque_timestamp_sample = attitude.actuation_sample_us;
      message.eso_update_count = shadow->update_count();
      message.eso_fault_count = shadow->fault_count();
      message.shadow_status_interval_ns = last_shadow_status_ns_ != 0 ?
        static_cast<std::uint64_t>(now_ns - last_shadow_status_ns_) : 0;
      last_shadow_status_ns_ = now_ns;
    } else if (decision.requested_mode == pregme::Mode::FullControl ||
      (decision.requested_mode == pregme::Mode::Shadow && shadow_candidate_controller_))
    {
      const bool mode3 = decision.requested_mode == pregme::Mode::FullControl;
      const auto & obs = mode3 ?
        ((control_active_ || full_result_.position_pairing.measurement_us != 0 ||
        full_result_.attitude_pairing.measurement_us != 0) ? full_result_ : hover_observation_) :
        shadow_fallback_obs_;
      const auto & p = obs.position_pairing;
      const auto & a = obs.attitude_pairing;
      message.position_eso_h_v_ned_m_s = floats(p.estimate.estimate.h);
      message.position_eso_innovation_ned_m_s = floats(p.estimate.estimate.innovation);
      message.position_eso_disturbance_hat_ned_m_s2 = floats(p.estimate.estimate.disturbance_hat);
      message.position_eso_status = static_cast<std::uint8_t>(p.estimate.status);
      message.position_eso_timestamp_sample = p.estimate.valid ? p.measurement_us : 0;
      message.position_eso_dt_s = p.dt_s;
      message.position_eso_thrust_timestamp_sample = p.estimate.valid ? p.input_last_us : 0;
      message.position_eso_attitude_timestamp_sample = p.estimate.valid ? p.orientation_us : 0;
      message.attitude_eso_h_omega_frd_rad_s = floats(a.estimate.estimate.h);
      message.attitude_eso_innovation_frd_rad_s = floats(a.estimate.estimate.innovation);
      message.attitude_eso_disturbance_hat_frd_rad_s2 = floats(a.estimate.estimate.disturbance_hat);
      message.attitude_eso_status = static_cast<std::uint8_t>(a.estimate.status);
      message.attitude_eso_timestamp_sample = a.estimate.valid ? a.measurement_us : 0;
      message.attitude_eso_dt_s = a.dt_s;
      message.attitude_eso_torque_timestamp_sample = a.estimate.valid ? a.input_last_us : 0;
      message.eso_update_count = mode3 ? full_eso_update_count_ : shadow_fallback_update_count_;
      message.eso_fault_count = mode3 ? full_eso_fault_count_ : shadow_fallback_fault_count_;
      message.shadow_status_interval_ns = !mode3 && last_shadow_status_ns_ != 0 ?
        static_cast<std::uint64_t>(now_ns - last_shadow_status_ns_) : 0;
      last_shadow_status_ns_ = mode3 ? 0 : now_ns;
    } else {
      message.position_eso_h_v_ned_m_s = {};
      message.position_eso_innovation_ned_m_s = {};
      message.position_eso_disturbance_hat_ned_m_s2 = {};
      message.position_eso_status = 0;
      message.position_eso_timestamp_sample = 0;
      message.position_eso_dt_s = 0.0;
      message.position_eso_thrust_timestamp_sample = 0;
      message.position_eso_attitude_timestamp_sample = 0;
      message.attitude_eso_h_omega_frd_rad_s = {};
      message.attitude_eso_innovation_frd_rad_s = {};
      message.attitude_eso_disturbance_hat_frd_rad_s2 = {};
      message.attitude_eso_status = 0;
      message.attitude_eso_timestamp_sample = 0;
      message.attitude_eso_dt_s = 0.0;
      message.attitude_eso_torque_timestamp_sample = 0;
      message.eso_update_count = 0;
      message.eso_fault_count = 0;
      message.shadow_status_interval_ns = 0;
      last_shadow_status_ns_ = 0;
    }
    status_pub_->publish(message);
  }

  // 按事件来源取对应的采样时间戳，写入 SafetyEvent.timestamp_sample。
  // 未知来源（如 Gate/Parameters/SimulationClock）退化到局部位置时间戳。
  std::uint64_t event_timestamp_sample(const EventSource source) const noexcept
  {
    switch (source) {
      case EventSource::LocalPosition: return state_.local_position_timestamp_sample_us;
      case EventSource::Attitude: return state_.attitude_timestamp_sample_us;
      case EventSource::AngularVelocity: return state_.angular_velocity_timestamp_sample_us;
      case EventSource::VehicleStatus: return state_.vehicle_status_timestamp_us;
      case EventSource::AllocatorStatus: return state_.allocator_timestamp_us;
      case EventSource::Reference: return state_.reference_timestamp_us;
      case EventSource::NativeThrust: return state_.native_thrust_timestamp_sample_us;
      case EventSource::NativeTorque: return state_.native_torque_timestamp_sample_us;
      default: return state_.local_position_timestamp_sample_us;
    }
  }

  // 发布边沿安全事件。无故障为 INFO，有故障为 WARNING；event_sequence_
  // 单调递增，接收端可据此检测丢事件。
  void publish_event(const pregme::SafetyDecision & decision, const EventSource source)
  {
    auto & message = event_message_;
    message.timestamp = static_cast<std::uint64_t>(get_clock()->now().nanoseconds() / 1000);
    message.timestamp_sample = event_timestamp_sample(source);
    message.level = decision.fault_flags == pregme::FaultNone ?
      eso_interfaces::msg::SafetyEvent::LEVEL_INFO :
      eso_interfaces::msg::SafetyEvent::LEVEL_WARNING;
    message.source = static_cast<std::uint8_t>(source);
    message.requested_mode = static_cast<std::uint8_t>(decision.requested_mode);
    message.active_mode = static_cast<std::uint8_t>(decision.active_mode);
    message.fault_flags = decision.fault_flags;
    message.reset_reason_flags = pending_reset_reason_flags_;
    message.reset_count = reset_count_;
    message.event_sequence = ++event_sequence_;
    message.reason = fault_reason_;
    event_pub_->publish(message);
  }

  // 按 PX4 Offboard 契约发布控制量：先声明「使用推力+力矩」的
  // OffboardControlMode，再发推力与力矩设定点，三者时间戳同源。
  // timestamp_sample 分别标注所依据的状态采样时刻（推力用位置通道、
  // 力矩用姿态通道），方便下游评估延迟。
  void publish_offboard()
  {
    px4_msgs::msg::OffboardControlMode offboard{};
    offboard.timestamp = static_cast<std::uint64_t>(get_clock()->now().nanoseconds() / 1000);
    offboard.thrust_and_torque = true;
    offboard_mode_pub_->publish(offboard);
  }

  void publish_control(const pregme::ControlOutput & output)
  {
    const auto timestamp = static_cast<std::uint64_t>(get_clock()->now().nanoseconds() / 1000);
    publish_offboard();
    px4_msgs::msg::VehicleThrustSetpoint thrust{};
    thrust.timestamp = timestamp;
    // Both halves describe this controller update. The position measurement's
    // own sample timestamp remains available in PregmeStatus.
    thrust.timestamp_sample = state_.angular_velocity_timestamp_sample_us;
    thrust.xyz = output.thrust_frd;
    thrust_pub_->publish(thrust);

    px4_msgs::msg::VehicleTorqueSetpoint torque{};
    torque.timestamp = timestamp;
    torque.timestamp_sample = state_.angular_velocity_timestamp_sample_us;
    torque.xyz = output.torque_frd;
    torque_pub_->publish(torque);
    last_output_ = output;
  }

  // ---- 运行期核心对象 ----
  bool bounded_enabled_{};
  double bounded_gain_{};
  std::uint64_t bounded_session_{};
  std::int64_t applied_ns_{}, correction_started_ns_{}, clipping_since_ns_{};
  pregme::ActuationCalibration calibration_{};
  eso_interfaces::msg::PregmeAllocation applied_{};
  rclcpp::Publisher<eso_interfaces::msg::PregmeCorrection>::SharedPtr correction_pub_;
  rclcpp::Subscription<eso_interfaces::msg::PregmeAllocation>::SharedPtr allocation_sub_;

#ifdef PREGME_V118_READONLY
  rclcpp::Subscription<px4_msgs::msg::TimesyncStatus>::SharedPtr sync_sub_;
  SourceTimeGuard source_clock_{};
  bool clock_ready_{false};
  std::array<SourceSampleTime, static_cast<std::size_t>(EventSource::NativeTorque) + 1> source_times_{};
#endif
  RuntimeConfig config_{};                 // 启动期校验后的完整配置
  pregme::SafetyGate gate_{};              // 无状态安全门
  pregme::InputState state_{};             // 最近一帧各通道数据快照
  pregme::ControlOutput last_output_{};    // 最近一次成功发布的控制量（供状态回显）
  pregme::SimulationClockGuard simulation_clock_guard_{};  // SITL 时钟对齐检查
  eso_interfaces::msg::PregmeStatus status_message_{};     // 复用的状态消息
  eso_interfaces::msg::SafetyEvent event_message_{};       // 复用的事件消息
  std::string fault_reason_{};             // 故障位对应的可读标签

  // ---- 各输入通道的高水位时间戳跟踪器（检测回退/归零）----
  pregme::TimestampTracker local_timestamp_{};
  pregme::TimestampTracker attitude_timestamp_{};
  pregme::TimestampTracker angular_velocity_timestamp_{};
  pregme::TimestampTracker vehicle_status_timestamp_{};
  pregme::TimestampTracker allocator_timestamp_{};
  pregme::TimestampTracker reference_timestamp_{};
  pregme::TimestampTracker native_thrust_timestamp_{};
  pregme::TimestampTracker native_torque_timestamp_{};

  // ---- 各通道最近一次被接受的接收时刻（steady_clock，纳秒）----
  // 0 表示尚未收到；SafetyGate 用它判断超时。
  std::int64_t local_received_ns_{0};
  std::int64_t attitude_received_ns_{0};
  std::int64_t angular_velocity_received_ns_{0};
  std::int64_t vehicle_status_received_ns_{0};
  std::int64_t allocator_status_received_ns_{0};
  std::int64_t reference_received_ns_{0};
  std::int64_t native_thrust_received_ns_{0};
  std::int64_t native_torque_received_ns_{0};

  // ---- 请求状态：由参数回调线程写、tick 线程读，因此用原子量 ----
  std::atomic<std::int64_t> requested_mode_{0};
  std::atomic<bool> enable_control_output_{false};
  bool use_sim_time_{false};

  // ---- 通道健康标志：valid = 消息有效位 + 数值有限；finite 单独保留，
  //      因为 SafetyInputs.values_finite 的检查范围随模式变化 ----
  bool local_valid_{false};
  bool attitude_valid_{false};
  bool angular_velocity_valid_{false};
  bool vehicle_status_valid_{false};
  bool allocator_status_valid_{false};
  bool reference_valid_{false};
  bool native_thrust_valid_{false};
  bool native_torque_valid_{false};
  bool local_finite_{false};
  bool attitude_finite_{false};
  bool angular_velocity_finite_{false};
  bool allocator_finite_{false};
  bool reference_finite_{false};
  bool native_thrust_finite_{false};
  bool native_torque_finite_{false};
  // ---- PX4 状态与重入/复位记录 ----
  bool armed_{false};
  bool offboard_{false};
  bool failsafe_{false};
  bool local_reset_initialized_{false};      // 是否已记录本地位置复位计数器基线
  bool attitude_reset_initialized_{false};   // 是否已记录姿态复位计数器基线
  bool pending_timestamp_event_{false};      // 本拍有待发布的时间戳事件
  bool reentry_required_{false};             // 是否要求先退出主动模式再重进
  bool reentry_clear_requested_{false};      // 参数回调请求解除重入锁存
  std::array<std::uint8_t, 4> local_reset_counters_{};  // xy/z/vxy/vz 四个计数器
  std::uint8_t attitude_reset_counter_{0};
  std::uint32_t reset_count_{0};                          // 累计复位/纪元切换次数
  std::uint32_t pending_reset_reason_flags_{pregme::ResetNone};  // 待发布的原因位
  std::uint32_t last_reset_reason_flags_{pregme::ResetNone};     // 最近一次原因位
  // previous_* 初值刻意取「不可能等于真实值」的值，保证首拍一定发布事件。
  std::uint32_t previous_fault_flags_{~0U};
  pregme::Mode previous_active_mode_{pregme::Mode::FullControl};
  EventSource pending_event_source_{EventSource::Gate};
  std::uint64_t event_sequence_{0};          // 事件序号，接收端据此检测丢失

  // ---- ROS 实体句柄：参数回调、订阅、发布器与定时器 ----
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr local_position_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr attitude_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAngularVelocity>::SharedPtr angular_velocity_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<px4_msgs::msg::ControlAllocatorStatus>::SharedPtr allocator_status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPositionSetpoint>::SharedPtr reference_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleThrustSetpoint>::SharedPtr native_thrust_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleTorqueSetpoint>::SharedPtr native_torque_sub_;
  rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr sensor_combined_sub_;
  rclcpp::Publisher<eso_interfaces::msg::FullControlLimits>::SharedPtr limits_pub_;
  rclcpp::Publisher<eso_interfaces::msg::FullControlPairing>::SharedPtr pairing_pub_;
  std::int64_t last_status_ns_{};
  rclcpp::Publisher<eso_interfaces::msg::FullControlTrace>::SharedPtr trace_pub_;
  rclcpp::Publisher<eso_interfaces::msg::FullControlTraceV2>::SharedPtr trace_v2_pub_;
  rclcpp::Publisher<eso_interfaces::msg::PregmeStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<eso_interfaces::msg::SafetyEvent>::SharedPtr event_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr land_request_pub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleThrustSetpoint>::SharedPtr thrust_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleTorqueSetpoint>::SharedPtr torque_pub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleControlMode>::SharedPtr control_mode_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr land_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  struct NativeHalf {
    std::array<float, 3> xyz{};
    std::uint64_t publication{};
  };
  pregme::SampleHistory<NativeHalf, 16> native_thrust_history_, native_torque_history_;
  pregme::SampleHistory<eso_interfaces::msg::PregmeAllocation, 16> native_allocation_history_;
  pregme::HoverAdmissionConfig hover_config_{};
  pregme::HoverAdmission hover_admission_{};
  pregme::FullControlResult hover_observation_{};
  pregme::PositionReference hover_reference_{};
  pregme::ControlOutput native_pair_{};
  std::uint32_t hover_denial_{pregme::HoverDisabled};
  std::uint64_t native_thrust_publication_us_{}, native_torque_publication_us_{};
  std::uint64_t native_pair_sample_us_{}, native_pair_publication_us_{}, native_pair_allocation_us_{};
  std::int64_t native_pair_received_ns_{};
  std::uint64_t control_mode_stamp_us_{}, hover_last_observed_us_{};
  std::uint64_t hover_admitted_us_{}, hover_first_heartbeat_us_{}, hover_first_output_us_{}, hover_last_heartbeat_us_{};
  bool native_control_{}, hover_transition_{};
  rclcpp::Publisher<eso_interfaces::msg::HoverHandover>::SharedPtr hover_pub_;

  std::optional<ShadowObserver> shadow_;
  std::uint64_t shadow_match_tolerance_us_{60000};
  pregme::EsoConfig shadow_position_eso_{};
  pregme::EsoConfig shadow_attitude_eso_{};
  std::int64_t last_shadow_status_ns_{};
  std::optional<pregme::FullController> controller_;
  std::optional<pregme::FullController> shadow_candidate_controller_;
  pregme::FullControlResult full_result_{};
  pregme::FullControlResult shadow_candidate_result_{};
  pregme::FullControlResult shadow_fallback_obs_{};
  bool shadow_candidate_valid_{false};
  std::uint64_t last_shadow_candidate_sample_us_{0};
  std::uint32_t full_eso_update_count_{0};
  std::uint32_t full_eso_fault_count_{0};
  std::uint32_t shadow_fallback_update_count_{0};
  std::uint32_t shadow_fallback_fault_count_{0};
  std::string diagnostics_sensor_combined_topic_{"/fmu/out/sensor_combined"};
  pregme::TimestampTracker imu_timestamp_{};
  std::int64_t imu_received_ns_{0};
  std::uint64_t imu_sample_us_{0};
  std::uint32_t imu_integral_dt_us_{0};
  std::uint8_t imu_clipping_{0};
  std::array<float, 3> imu_specific_force_frd_{};
  bool imu_valid_{false};
  std::uint64_t last_controller_sample_us_{0};
  std::int64_t prepared_since_ns_{0};
  std::int64_t first_output_ns_{0};
  std::int64_t offboard_since_ns_{0};
  std::int64_t allocation_bad_since_ns_{0};
  std::uint64_t allocation_bad_since_sample_us_{};
  std::int64_t control_mode_received_ns_{0};
  std::uint64_t land_stamp_us_{};
  std::int64_t land_received_ns_{0};
  std::array<float, 3> unallocated_thrust_{};
  std::array<float, 3> unallocated_torque_{};
  bool full_ready_{false};
  bool control_active_{false};
  bool allocation_only_{false};
  bool landed_{true};
  bool allocator_hardware_valid_{false};
};

}  // namespace pregme_control

// 进程入口：构造节点（参数非法会在此抛异常并终止）后进入单线程执行器。
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pregme_control::PregmeControlNode>());
  rclcpp::shutdown();
  return 0;
}
