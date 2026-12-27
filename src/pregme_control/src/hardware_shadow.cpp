#include "pregme_control/hardware_observer.hpp"
#include "pregme_control/hardware_profile.hpp"
#include "pregme_core/safety_gate.hpp"
#include "pregme_core/timestamp_tracker.hpp"

#include <chrono>
#include <iostream>
#include <numeric>
#include <rclcpp/rclcpp.hpp>
#include <eso_interfaces/msg/pregme_status.hpp>
#include <px4_msgs/msg/control_allocator_status.hpp>
#include <px4_msgs/msg/timesync_status.hpp>
#include <px4_msgs/msg/vehicle_angular_velocity.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_local_position_setpoint.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_thrust_setpoint.hpp>
#include <px4_msgs/msg/vehicle_torque_setpoint.hpp>

#ifdef PREGME_D41_TRACE
namespace d41 {
#include "copy.inc"
}
#endif
namespace pregme_control
{
namespace
{
namespace px = px4_msgs::msg;
using Status = eso_interfaces::msg::PregmeStatus;
using Sync = px::TimesyncStatus;
using Vec = std::array<float, 3>;
static_assert(px::VehicleLocalPosition::MESSAGE_VERSION == 1 && px::VehicleStatus::MESSAGE_VERSION == 4);

ObservationClock clocks()
{
  using namespace std::chrono;
  const auto steady = duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
  return {duration_cast<microseconds>(system_clock::now().time_since_epoch()).count(), steady};
}

bool finite(const Vec & v)
{
  return std::all_of(v.begin(), v.end(), [](float x) {return std::isfinite(x);});
}

Vec floats(const pregme::Vector3d & v)
{
  return {float(v[0]), float(v[1]), float(v[2])};
}

enum Stream : size_t {Position, Rotation, Gyro, Commander, Allocator, Reference, Thrust, Torque};
struct Input {
  pregme::TimestampTracker high;
  SourceSampleTime time;
  bool valid{};
};

class HardwareShadow final : public rclcpp::Node
{
public:
  explicit HardwareShadow(bool synthetic_only)
  : Node("pregme_control", rclcpp::NodeOptions().enable_rosout(false)
      .start_parameter_event_publisher(false))
  {
    mode_ = declare_parameter<int64_t>("mode", 0);
    if (declare_parameter<bool>("enable_control_output", false) || get_parameter("use_sim_time").as_bool()) {
      throw std::invalid_argument("hardware observation requires output and simulation off");
    }
    profile_ = read_hardware_profile(*this, synthetic_only);
    if (profile_.calibrated) {observer_.emplace(profile_.shadow);}
    if (!allowed(mode_)) {throw std::invalid_argument("requires mode 0 or calibrated mode 1");}
#ifdef PREGME_D41_TRACE
    recorder_.emplace(std::getenv("D41_FILE"), profile_.digest, mode_, d41::layout_hash);
#endif
    changes_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
#ifdef PREGME_D41_TRACE
        const auto t = clocks();
        auto trace = begin_trace(10, t, d41::Rejected);
        if (!params.empty() && params[0].get_name() == "mode" &&
          params[0].get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
        {
          d41::event.request_present = true;
          d41::event.request = params[0].as_int();
        }
#endif
        rcl_interfaces::msg::SetParametersResult result;
        // No partial state change on rejected batches or duplicate keys.
        result.successful = params.size() == 1 && params[0].get_name() == "mode" &&
          params[0].get_type() == rclcpp::ParameterType::PARAMETER_INTEGER &&
          allowed(params[0].as_int());
        if (!result.successful) {
          result.reason = "only a single mode 0 or calibrated mode 1 request is allowed";
        } else if (mode_ != params[0].as_int()) {
          mode_ = params[0].as_int();
#ifdef PREGME_D41_TRACE
          d41::event.clear = d41::Switch;
#endif
          restart(clocks());
          for (auto & input : inputs_) {input.valid = false;}
        }
#ifdef PREGME_D41_TRACE
        if (result.successful) {d41::event.decision = d41::Mode;}
#endif
        return result;
      });
    listen<Position, px::VehicleLocalPosition>("vehicle_local_position_v1");
    listen<Rotation, px::VehicleAttitude>("vehicle_attitude");
    listen<Gyro, px::VehicleAngularVelocity>("vehicle_angular_velocity");
    listen<Commander, px::VehicleStatus>("vehicle_status_v4");
    listen<Allocator, px::ControlAllocatorStatus>("control_allocator_status");
    listen<Reference, px::VehicleLocalPositionSetpoint>("vehicle_local_position_setpoint");
    listen<Thrust, px::VehicleThrustSetpoint>("vehicle_thrust_setpoint");
    listen<Torque, px::VehicleTorqueSetpoint>("vehicle_torque_setpoint");
    subscriptions_.push_back(create_subscription<Sync>(fixed("/fmu/out/timesync_status"),
      rclcpp::SensorDataQoS(), [this](const Sync & m) {
        const auto t = clocks();
#ifdef PREGME_D41_TRACE
        auto trace = begin_trace(8, t, d41::SyncRejected);
        d41::copy(d41::event.raw, m);
#endif
        if (m.source_protocol == Sync::SOURCE_PROTOCOL_DDS) {
          clock_.observe(t.wall, t.steady, m.timestamp, m.remote_timestamp,
            m.observed_offset, m.estimated_offset, m.round_trip_time);
        } else {
          clock_.reset();
        }
        evaluate(t);
#ifdef PREGME_D41_TRACE
        if (trusted_) {d41::event.decision = d41::Trusted;}
        else if (clock_.trace_floor()) {d41::event.decision = d41::Pending;}
#endif
      }));
    status_ = create_publisher<Status>(fixed("/eso/pregme/status"), 10);
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {publish_status();});
  }

private:
#ifdef PREGME_D41_TRACE
  std::optional<d41::Recorder> recorder_;
  uint64_t seq_{}, epoch_id_{}, clear_id_{};
  struct Finish {
    HardwareShadow * node;
    ~Finish() noexcept {node->finish_trace();}
  };

  Finish begin_trace(uint8_t topic, ObservationClock t, d41::Decision decision) noexcept
  {
    auto & e = d41::event;
    e = {};
    e.seq = ++seq_;
    e.topic = topic;
    e.decision = decision;
    e.wall = t.wall;
    e.steady = t.steady;
    if (topic < inputs_.size()) {e.high = inputs_[topic].high.high_water_us();}
    return {this};
  }

  void finish_trace() noexcept
  {
    auto & e = d41::event;
    e.mode = mode_;
    e.epoch = epoch_id_;
    e.epoch_floor = clock_.trace_floor();
    e.trusted = trusted_;
    e.floor = floor_;
    e.clear_id = clear_id_;
    e.mask = e.gated ? mask_ : 0;
    e.running = running_;
    e.history = history_;
    e.resets = resets_;
    e.faults = faults_;
    e.updates = updates_;
    recorder_->push(e);
  }

#endif
  bool allowed(int64_t mode) const {return mode == 0 || (mode == 1 && observer_);}

  std::string fixed(const std::string & name)
  {
    if (get_node_topics_interface()->resolve_topic_name(name) != name) {
      throw std::invalid_argument("hardware topics cannot be remapped");
    }
    return name;
  }

  void restart(ObservationClock t)
  {
#ifdef PREGME_D41_TRACE
    if (d41::event.clear == d41::Switch) {
      // A switch uses restart's actual clocks, as in the uninstrumented path.
      d41::event.wall = t.wall;
      d41::event.steady = t.steady;
    }
    ++clear_id_;
#endif
    if (observer_) {observer_->reset();}
    floor_ = t.wall;
    history_ = 0;
    running_ = false;
  }

  void epoch(ObservationClock t)
  {
#ifdef PREGME_D41_TRACE
    d41::event.clear = d41::Lost;
#endif
    restart(t);
    inputs_ = {};
    data_ = Status{};
    local_counts_.reset();
    attitude_count_.reset();
    failsafe_ = false;
    reset_flags_ |= pregme::ResetPx4TimeEpoch;
    ++resets_;
    trusted_ = false;
  }

  pregme::SafetyDecision evaluate(ObservationClock t)
  {
    const bool trusted = clock_.trusted(t.wall, t.steady);
    if (trusted_ && !trusted) {epoch(t);}
#ifdef PREGME_D41_TRACE
    if (trusted && !trusted_) {++epoch_id_;}
#endif
    trusted_ = trusted;
    pregme::SafetyInputs s;
    s.now_ns = t.steady * 1000;
    s.timestamp_monotonic = trusted_ && !timestamp_event_;
    s.estimator_reset = reset_flags_ != 0;
    s.values_finite = finite(data_.position_ned) && finite(data_.velocity_ned) &&
      finite(data_.angular_velocity_frd) && finite(data_.unallocated_thrust_frd) &&
      finite(data_.unallocated_torque_frd) &&
      std::all_of(data_.attitude_wxyz.begin(), data_.attitude_wxyz.end(),
        [](float x) {return std::isfinite(x);}) &&
      (!mode_ || (finite(data_.native_thrust_setpoint_frd) && finite(data_.native_torque_setpoint_frd)));
    s.failsafe = failsafe_;
    mask_ = 0;
    for (size_t i = 0; i < inputs_.size(); ++i) {
      auto & input = inputs_[i];
      const bool ordered = !input.time.rejected && !input.high.fault_latched();
      s.timestamp_monotonic &= ordered;
      input.valid &= trusted_ && ordered && t.current(input.time);
      if (input.valid) {mask_ |= 1U << i;}
    }
    auto set = [&](Stream id, bool & valid, int64_t & received) {
        valid = inputs_[id].valid;
        received = inputs_[id].time.received * 1000;
      };
    set(Position, s.local_position_valid, s.local_position_received_ns);
    set(Rotation, s.attitude_valid, s.attitude_received_ns);
    set(Gyro, s.angular_velocity_valid, s.angular_velocity_received_ns);
    set(Commander, s.vehicle_status_valid, s.vehicle_status_received_ns);
    set(Allocator, s.allocator_status_valid, s.allocator_status_received_ns);
    set(Reference, s.reference_valid, s.reference_received_ns);
    set(Thrust, s.native_thrust_valid, s.native_thrust_received_ns);
    set(Torque, s.native_torque_valid, s.native_torque_received_ns);
    auto d = gate_.evaluate(mode_, false, false, s);
#ifdef PREGME_D41_TRACE
    d41::event.gated = true;
    d41::event.reset_flags = reset_flags_;
    d41::event.flags = d.fault_flags;
#endif
    if (running_ && (!d.inputs_valid || !observer_->current(t))) {
#ifdef PREGME_D41_TRACE
      d41::event.clear = d.inputs_valid ? d41::Expired : d41::Gate;
#endif
      if (d.inputs_valid) {timing_fault_ = true;}
      ++faults_;
      restart(t);
    }
    return d;
  }

  template<Stream id, typename Message>
  void listen(const std::string & suffix)
  {
    subscriptions_.push_back(create_subscription<Message>(fixed("/fmu/out/" + suffix),
      rclcpp::SensorDataQoS(), [this](const Message & m) {
        const auto t = clocks();
#ifdef PREGME_D41_TRACE
        auto trace = begin_trace(id, t, d41::Untrusted);
        auto & e = d41::event;
        d41::copy(e.raw, m);
#endif
        evaluate(t);  // Expire old histories BEFORE a fresh message can mask a gap.
        if (!trusted_) {return;}
        auto stamp = m.timestamp;
        if constexpr (id != Commander && id != Allocator && id != Reference) {
          stamp = m.timestamp_sample;
        }
        auto & in = inputs_[id];
#ifdef PREGME_D41_TRACE
        e.decision = stamp && stamp == in.high.high_water_us() ? d41::Duplicate : d41::Regression;
#endif
        if (stamp && stamp == in.high.high_water_us()) {return;}
        int64_t limit = id == Commander ? 750000 : id == Allocator ? 250000 : 200000;
        if (mode_ && id != Commander && id != Allocator && id != Reference) {
          limit = profile_.shadow.input_timeout_ns / 1000;
        }
        if (!clock_.in_epoch(stamp) || !SourceTimeGuard::fresh(stamp, m.timestamp, t.wall, limit)) {
#ifdef PREGME_D41_TRACE
          e.decision = !stamp ? d41::Zero : !clock_.in_epoch(stamp) ? d41::Epoch :
            stamp > m.timestamp ? d41::AfterPublication :
            m.timestamp > uint64_t(t.wall) ? d41::Future : d41::Old;
#endif
          timestamp_event_ = true;
          in.time.rejected = true;
        } else if (pregme::timestamp_is_new(in.high.observe(stamp))) {
#ifdef PREGME_D41_TRACE
          e.decision = d41::Accepted;
#endif
          in.time.accept(stamp, t.wall, t.steady, limit);
          in.valid = ingest(m);
        } else if (id == Commander) {
          // A fresh status regression also requires a new pair of DDS witnesses.
          clock_.reset();
        } else {
          timestamp_event_ = true;
        }
        const auto decision = evaluate(t);
        if (!mode_ || timing_fault_ || !decision.inputs_valid || stamp < floor_ || !in.valid) {return;}
        observe(id, in.time, t);
      }));
  }

  void observe(Stream id, SourceSampleTime time, ObservationClock now)
  {
    running_ = true;
    auto & obs = *observer_;
    if (id == Rotation) {obs.rotation(data_.attitude_wxyz, time);}
    if (id == Thrust) {obs.thrust(data_.native_thrust_setpoint_frd, time);}
    if (id == Torque) {obs.torque(data_.native_torque_setpoint_frd, time);}
    history_ |= 1U << id;
    constexpr auto required = (1U << Rotation) | (1U << Thrust) | (1U << Torque);
    if ((history_ & required) != required || (id != Position && id != Gyro)) {return;}
    const bool ok = id == Position ? obs.velocity(data_.velocity_ned, time, now) :
      obs.omega(data_.angular_velocity_frd, time, now);
#ifdef PREGME_D41_TRACE
    d41::event.decision = !ok ? d41::Failed :
      d41::event.step.integrated ? d41::Integrated : d41::Initialized;
    if (!ok) {d41::event.clear = d41::Observation;}
#endif
    if (!ok) {
      ++faults_;
      timing_fault_ = true;
      restart(now);
    } else if ((id == Position ? obs.position() : obs.attitude()).update.integrated) {
      ++updates_;
    }
  }

  bool ingest(const px::VehicleLocalPosition & m)
  {
    data_.position_ned = {m.x, m.y, m.z};
    data_.velocity_ned = {m.vx, m.vy, m.vz};
    const std::array<uint8_t, 4> counts{m.xy_reset_counter, m.z_reset_counter,
      m.vxy_reset_counter, m.vz_reset_counter};
    if (local_counts_ && counts != *local_counts_) {
      for (size_t i = 0; i < counts.size(); ++i) {
        if (counts[i] != (*local_counts_)[i]) {reset_flags_ |= 1U << i;}
      }
      ++resets_;
    }
    local_counts_ = counts;
    return m.xy_valid && m.z_valid && m.v_xy_valid && m.v_z_valid &&
           finite(data_.position_ned) && finite(data_.velocity_ned);
  }
  bool ingest(const px::VehicleAttitude & m)
  {
    if (attitude_count_ && *attitude_count_ != m.quat_reset_counter) {
      ++resets_;
      reset_flags_ |= pregme::ResetAttitude;
    }
    attitude_count_ = m.quat_reset_counter;
    data_.attitude_wxyz = m.q;
    const float n = std::inner_product(m.q.begin(), m.q.end(), m.q.begin(), 0.F);
    return n >= 0.81F && n <= 1.21F;
  }
  bool ingest(const px::VehicleAngularVelocity & m)
  {
    data_.angular_velocity_frd = m.xyz;
    return finite(m.xyz);
  }
  bool ingest(const px::VehicleStatus & m)
  {
    failsafe_ = m.failsafe;
    return m.arming_state == m.ARMING_STATE_ARMED || m.arming_state == m.ARMING_STATE_DISARMED;
  }
  bool ingest(const px::ControlAllocatorStatus & m)
  {
    data_.unallocated_torque_frd = m.unallocated_torque;
    data_.unallocated_thrust_frd = m.unallocated_thrust;
    return !m.motor_stop_mask && !m.handled_motor_failure_mask &&
           !m.actuator_group_preflight_check_active && m.torque_setpoint_achieved &&
           m.thrust_setpoint_achieved && finite(m.unallocated_thrust) && finite(m.unallocated_torque);
  }
  bool ingest(const px::VehicleLocalPositionSetpoint & m)
  {
    data_.reference_position_ned = {m.x, m.y, m.z};
    data_.reference_velocity_ned = {m.vx, m.vy, m.vz};
    data_.reference_acceleration_ned = m.acceleration;
    data_.reference_yaw_ned = m.yaw;
    data_.reference_yawspeed_ned = m.yawspeed;
    return finite(data_.reference_position_ned) && finite(data_.reference_velocity_ned) &&
           finite(m.acceleration) && std::isfinite(m.yaw) && std::isfinite(m.yawspeed);
  }
  bool ingest(const px::VehicleThrustSetpoint & m)
  {
    data_.native_thrust_setpoint_frd = m.xyz;
    return finite(m.xyz) && m.xyz[0] == 0 && m.xyz[1] == 0 && m.xyz[2] <= 0 && m.xyz[2] >= -1;
  }
  bool ingest(const px::VehicleTorqueSetpoint & m)
  {
    data_.native_torque_setpoint_frd = m.xyz;
    return finite(m.xyz) && std::all_of(m.xyz.begin(), m.xyz.end(),
      [](float x) {return std::abs(x) <= 1;});
  }

  void publish_status()
  {
    const auto t = clocks();
#ifdef PREGME_D41_TRACE
    auto trace = begin_trace(9, t, d41::Tick);
#endif
    const auto decision = evaluate(t);
    Status m = data_;  // data_ only contains PX4 input echoes, never old estimates.
    m.timestamp = t.wall;
    m.local_position_timestamp_sample = inputs_[Position].time.stamp;
    m.attitude_timestamp_sample = inputs_[Rotation].time.stamp;
    m.timestamp_sample = m.angular_velocity_timestamp_sample = inputs_[Gyro].time.stamp;
    m.vehicle_status_timestamp = inputs_[Commander].time.stamp;
    m.allocator_timestamp = inputs_[Allocator].time.stamp;
    m.reference_timestamp = inputs_[Reference].time.stamp;
    m.native_thrust_timestamp_sample = inputs_[Thrust].time.stamp;
    m.native_torque_timestamp_sample = inputs_[Torque].time.stamp;
    m.active_mode = m.requested_mode = mode_;
    m.validity_flags = mask_;
    m.fault_flags = decision.fault_flags | (timing_fault_ ? Status::FAULT_OBSERVER_TIMING : 0U);
    m.input_valid = m.fault_flags == 0;
    m.reset_count = resets_;
    m.reset_reason_flags = reset_flags_;
    m.reason = !trusted_ ? "dds_time_untrusted" :
      (m.fault_flags & Status::FAULT_TIMESTAMP) ? "source_time_rejected" :
      !m.input_valid ? "invalid_input" : !profile_.calibrated ? "uncalibrated" : "read_only";
    m.fixture_id = profile_.identity;
    m.parameter_set_sha256 = profile_.digest;
    m.has_placeholder = profile_.identity != "measured_frd";
    m.fixture_watermark = profile_.identity + ":" + profile_.version + ":" + profile_.digest.substr(0, 12);
    m.position_eso_status = m.attitude_eso_status = uint8_t(pregme::EsoStatus::NeedsReset);
    m.eso_update_count = updates_;
    m.eso_fault_count = faults_;
    m.shadow_status_interval_ns = last_tick_ ? (t.steady - last_tick_) * 1000 : 0;
    last_tick_ = t.steady;
    if (mode_ && m.input_valid && running_) {
      const auto & p = observer_->position();
      const auto & a = observer_->attitude();
      m.position_eso_h_v_ned_m_s = floats(p.update.estimate.h);
      m.position_eso_innovation_ned_m_s = floats(p.update.estimate.innovation);
      m.position_eso_disturbance_hat_ned_m_s2 = floats(p.update.estimate.disturbance_hat);
      m.position_eso_status = uint8_t(p.update.status);
      m.position_eso_timestamp_sample = p.timestamp_sample_us;
      m.position_eso_dt_s = p.dt_s;
      m.position_eso_thrust_timestamp_sample = p.actuation_sample_us;
      m.position_eso_attitude_timestamp_sample = p.orientation_sample_us;
      m.attitude_eso_h_omega_frd_rad_s = floats(a.update.estimate.h);
      m.attitude_eso_innovation_frd_rad_s = floats(a.update.estimate.innovation);
      m.attitude_eso_disturbance_hat_frd_rad_s2 = floats(a.update.estimate.disturbance_hat);
      m.attitude_eso_status = uint8_t(a.update.status);
      m.attitude_eso_timestamp_sample = a.timestamp_sample_us;
      m.attitude_eso_dt_s = a.dt_s;
      m.attitude_eso_torque_timestamp_sample = a.actuation_sample_us;
    }
#ifdef PREGME_D41_TRACE
    d41::copy(d41::event.raw, m);
#endif
    status_->publish(m);
    reset_flags_ = 0;
    timing_fault_ = timestamp_event_ = false;
  }

  int64_t mode_{}, last_tick_{};
  uint64_t floor_{};
  HardwareProfile profile_;
  std::optional<HardwareObserver> observer_;
  pregme::SafetyGate gate_{{200000000, 250000000, 200000000, 200000000, 750000000, 750000000}};
  SourceTimeGuard clock_;
  std::array<Input, 8> inputs_{};
  bool trusted_{}, running_{}, failsafe_{}, timing_fault_{}, timestamp_event_{};
  uint32_t mask_{}, history_{}, reset_flags_{}, resets_{}, faults_{}, updates_{};
  std::optional<std::array<uint8_t, 4>> local_counts_;
  std::optional<uint8_t> attitude_count_;
  Status data_;
  OnSetParametersCallbackHandle::SharedPtr changes_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int run_hardware_shadow(int argc, char ** argv, bool synthetic_only)
{
  try {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HardwareShadow>(synthetic_only));
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "D0 rejected: " << error.what() << '\n';
    return 2;
  }
}
}  // namespace pregme_control
