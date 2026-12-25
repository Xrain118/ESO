#pragma once

#include <algorithm>
#include <cstdint>
#include <limits>

namespace pregme
{

class SimulationClockGuard
{
public:
  bool observe(
    const std::int64_t ros_time_ns, const std::uint64_t px4_timestamp_us,
    const std::int64_t received_steady_ns, const std::int64_t tolerance_ns,
    const bool allow_shared_clock_tick = false) noexcept
  {
    if (ros_time_ns <= 0 || px4_timestamp_us == 0U || received_steady_ns <= 0 ||
      px4_timestamp_us > std::numeric_limits<std::int64_t>::max() / 1000ULL || tolerance_ns < 0)
    {
      pair_valid_ = false;
      return false;
    }
    // 同一仿真时钟刻度可覆盖多个 EKF 样本，重复刻度不得续期。
    const bool repeated = ros_time_ns == last_ros_time_ns_;
    if (ros_time_ns < last_ros_time_ns_ || (repeated && !allow_shared_clock_tick)) {
      pair_valid_ = false;
      return false;
    }
    const auto px4_time_ns = static_cast<std::int64_t>(px4_timestamp_us * 1000ULL);
    const auto offset_ns = px4_time_ns - ros_time_ns;
    if (!initialized_) {
      offset_ns_ = offset_ns;
      initialized_ = true;
    }
    // 转为无符号后再相减，避免极端时间戳差值导致有符号溢出。
    const auto delta = static_cast<std::uint64_t>(std::max(offset_ns, offset_ns_)) -
      static_cast<std::uint64_t>(std::min(offset_ns, offset_ns_));
    const bool within_tolerance = delta <= static_cast<std::uint64_t>(tolerance_ns);
    if (repeated) {
      pair_valid_ = pair_valid_ && within_tolerance;
      return pair_valid_;
    }
    pair_valid_ = within_tolerance;
    last_ros_time_ns_ = ros_time_ns;
    last_received_steady_ns_ = received_steady_ns;
    return pair_valid_;
  }

  bool valid(
    const std::int64_t now_steady_ns, const std::int64_t timeout_ns,
    const bool use_sim_time, const bool explicit_permission) const noexcept
  {
    return explicit_permission && aligned(now_steady_ns, timeout_ns, use_sim_time);
  }

  bool aligned(
    const std::int64_t now_steady_ns, const std::int64_t timeout_ns,
    const bool use_sim_time) const noexcept
  {
    return use_sim_time && initialized_ && pair_valid_ &&
           last_received_steady_ns_ > 0 && now_steady_ns >= last_received_steady_ns_ &&
           now_steady_ns - last_received_steady_ns_ <= timeout_ns;
  }

  void reset() noexcept
  {
    initialized_ = false;
    pair_valid_ = false;
    offset_ns_ = 0;
    last_ros_time_ns_ = 0;
    last_received_steady_ns_ = 0;
  }

private:
  bool initialized_{false};
  bool pair_valid_{false};
  std::int64_t offset_ns_{0};
  std::int64_t last_ros_time_ns_{0};
  std::int64_t last_received_steady_ns_{0};
};

}  // namespace pregme
