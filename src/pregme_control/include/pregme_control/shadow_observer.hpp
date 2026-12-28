#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "pregme_core/tri_math.hpp"
#include "pregme_core/types.hpp"
#include "pregme_core/known_input.hpp"
#include "pregme_core/sample_history.hpp"
#include "pregme_core/timestamp_tracker.hpp"

namespace pregme_control
{

struct ShadowConfig {
  pregme::ActuationCalibration calibration{};
  pregme::EsoConfig position{};
  pregme::EsoConfig attitude{};
  std::uint64_t match_tolerance_us{};
  std::int64_t input_timeout_ns{};
  std::optional<pregme::TriPositionConfig> tri_position{};
};

[[nodiscard]] bool is_valid(const ShadowConfig & config) noexcept;

struct ShadowEstimate {
  pregme::EsoUpdate update{};
  std::uint64_t timestamp_sample_us{};
  double dt_s{};
  // 本拍匹配的原生指令与姿态时间戳。对应的已知输入从本拍起向前保持，
  // 不回填刚结束的积分区间，亦不表示分配后的实测推力和力矩。
  std::uint64_t actuation_sample_us{};
  std::uint64_t orientation_sample_us{};
};

// 位置与姿态分别跟随速度、角速度的 PX4 采样时间，互不代替对方的积分时钟。
class ShadowObserver
{
public:
  explicit ShadowObserver(const ShadowConfig & config) noexcept;

  void reset() noexcept;
  void record_attitude(
    const std::array<float, 4> & q, std::uint64_t stamp, std::int64_t received) noexcept;
  void record_thrust(
    const std::array<float, 3> & thrust, std::uint64_t stamp, std::int64_t received) noexcept;
  void record_torque(
    const std::array<float, 3> & torque, std::uint64_t stamp, std::int64_t received) noexcept;
  void record_reference(const pregme::InputState & state, std::int64_t received) noexcept;
  // 仅由位置回调调用。Tri 位置段和旧平台的 ESO 互斥。
  std::uint32_t observe_position(const pregme::InputState & state, std::int64_t received) noexcept;
  const auto & tracking() const noexcept {return tracking_;}
  bool segmented() const noexcept {return segments_.has_value();}
  void position_sample(
    const std::array<float, 3> & velocity, std::uint64_t stamp, std::int64_t received) noexcept;
  void attitude_sample(
    const std::array<float, 3> & omega, std::uint64_t stamp, std::int64_t received) noexcept;
  void invalidate_position(pregme::EsoStatus reason) noexcept;
  void invalidate_attitude(pregme::EsoStatus reason) noexcept;
  void clear_orientation(pregme::EsoStatus reason) noexcept;
  void clear_thrust(pregme::EsoStatus reason) noexcept;
  void clear_torque(pregme::EsoStatus reason) noexcept;
  void expire(std::int64_t now) noexcept;

  const ShadowEstimate & position() const noexcept {return position_.estimate;}
  const ShadowEstimate & attitude() const noexcept {return attitude_.estimate;}
  std::uint32_t update_count() const noexcept {return update_count_;}
  std::uint32_t fault_count() const noexcept {return fault_count_;}

private:
  template<typename Value>
  using History = pregme::SampleHistory<Value>;

  struct Channel {
    pregme::VariableGainEso observer;
    ShadowEstimate estimate{};
    pregme::TimestampTracker samples{};
    std::int64_t last_observation_receipt{};
    std::int64_t oldest_input_receipt{};

    void reset(pregme::EsoStatus reason = pregme::EsoStatus::NeedsReset) noexcept;
  };

  template<std::size_t N>
  void record(
    History<std::array<float, N>> & history, Channel & channel,
    const std::array<float, N> & value, std::uint64_t stamp, std::int64_t received) noexcept;
  bool accept(Channel & channel, std::uint64_t stamp, std::int64_t received) noexcept;
  void expire(Channel & channel, std::int64_t now) noexcept;
  void update(
    Channel & channel, const std::array<float, 3> & observation,
    const pregme::Vector3d & input, std::uint64_t stamp, std::int64_t received,
    std::int64_t oldest_input_receipt, std::uint64_t actuation_stamp,
    std::uint64_t orientation_stamp = 0) noexcept;
  void invalidate(Channel & channel, pregme::EsoStatus reason) noexcept;

  History<pregme::PositionReference> references_;
  std::optional<pregme::TriPositionSegments> segments_;
  std::optional<pregme::TriPositionValues> tracking_;
  std::uint64_t consumed_reference_{};

  ShadowConfig config_;
  bool config_valid_{};
  Channel position_;
  Channel attitude_;
  History<std::array<float, 4>> orientation_;
  History<std::array<float, 3>> thrust_;
  History<std::array<float, 3>> torque_;
  std::uint32_t update_count_{};
  std::uint32_t fault_count_{};
};

}  // namespace pregme_control
