#pragma once

#include <cstdint>

namespace pregme_control
{

// PX4 v1.18 uXRCE serializes timestamp and timestamp_sample in Agent time.
// remote_timestamp is already in that domain. Never learn a clock offset from data.
class SourceTimeGuard
{
public:
  static bool fresh(
    std::uint64_t stamp_us, std::uint64_t publication_us, std::int64_t wall_us,
    std::int64_t limit_us) noexcept
  {
    return wall_us > 0 && limit_us > 0 && stamp_us != 0 && stamp_us <= publication_us &&
           publication_us <= static_cast<std::uint64_t>(wall_us) &&
           static_cast<std::uint64_t>(wall_us) - stamp_us <= static_cast<std::uint64_t>(limit_us);
  }

  // TimesyncStatus has no convergence bit. Require two independently progressing
  // DDS exchanges with bounded latency, residual and change of estimated offset.
  void observe(
    std::int64_t wall_us, std::int64_t steady_us, std::uint64_t stamp_us,
    std::uint64_t remote_us, std::int64_t observed_us, std::int64_t estimated_us,
    std::uint32_t rtt_us) noexcept
  {
    if (steady_us <= 0 || !fresh(stamp_us, stamp_us, wall_us, 250000) ||
      !fresh(remote_us, remote_us, wall_us, 250000) ||
      (stamp_us >= remote_us ? stamp_us - remote_us : remote_us - stamp_us) > 20000 ||
      // PX4 uptime is positive and smaller than Agent Unix time.
      !plausible(remote_us, observed_us) || !plausible(remote_us, estimated_us) ||
      rtt_us >= 10000 || distance(observed_us, estimated_us) > kToleranceUs)
    {
      reset();
      return;
    }
    if (anchor_steady_ != 0 &&
      (!continuous(wall_us, steady_us) || steady_us - anchor_steady_ < 100000 ||
      stamp_us <= stamp_ || stamp_us - stamp_ < 100000 ||
      remote_us <= remote_ || remote_us - remote_ < 100000 ||
      distance(estimated_us, estimate_) > kToleranceUs))
    {
      reset();
      return;
    }
    if (anchor_steady_ == 0) {
      epoch_floor_ = remote_us;
    }
    ready_ = anchor_steady_ != 0;
    anchor_wall_ = last_wall_ = wall_us;
    anchor_steady_ = last_steady_ = steady_us;
    stamp_ = stamp_us;
    remote_ = remote_us;
    estimate_ = estimated_us;
  }

  bool trusted(std::int64_t wall_us, std::int64_t steady_us) noexcept
  {
    if (!continuous(wall_us, steady_us)) {
      reset();
      return false;
    }
    last_wall_ = wall_us;
    last_steady_ = steady_us;
    return ready_;
  }

  // Data queued before reacquisition must not seed the new high-water marks.
  bool in_epoch(std::uint64_t stamp_us) const noexcept
  {
    return ready_ && stamp_us >= epoch_floor_;
  }

#ifdef PREGME_D41_TRACE
  std::uint64_t trace_floor() const noexcept {return epoch_floor_;}
#endif

  void reset() noexcept {*this = SourceTimeGuard{};}

private:
  static constexpr std::uint64_t kToleranceUs = 5000;

  // Offsets may be negative. Subtract in unsigned arithmetic, including INT64_MIN.
  static std::uint64_t distance(std::int64_t a, std::int64_t b) noexcept
  {
    return a >= b ? static_cast<std::uint64_t>(a) - static_cast<std::uint64_t>(b) :
           static_cast<std::uint64_t>(b) - static_cast<std::uint64_t>(a);
  }

  static bool plausible(std::uint64_t remote, std::int64_t offset) noexcept
  {
    return offset < 0 && distance(offset, 0) < remote;
  }

  bool continuous(std::int64_t wall_us, std::int64_t steady_us) const noexcept
  {
    return anchor_steady_ > 0 && wall_us >= last_wall_ && steady_us >= last_steady_ &&
           steady_us - anchor_steady_ <= 2500000 &&
           distance(wall_us - anchor_wall_, steady_us - anchor_steady_) <= kToleranceUs;
  }

  bool ready_{false};
  std::int64_t anchor_wall_{0}, anchor_steady_{0}, last_wall_{0}, last_steady_{0}, estimate_{0};
  std::uint64_t stamp_{0}, remote_{0}, epoch_floor_{0};
};

// A message arriving late only has the remainder of its source-age budget.
// Checking both clocks prevents a slow or adjusted wall clock extending that budget.
struct SourceSampleTime
{
  void accept(
    std::uint64_t stamp_us, std::int64_t wall_us, std::int64_t steady_us,
    std::int64_t limit_us) noexcept
  {
    stamp = stamp_us;
    received = steady_us;
    budget = limit_us - (wall_us - static_cast<std::int64_t>(stamp_us));
    limit = limit_us;
    rejected = false;
  }

  bool current(std::int64_t wall_us, std::int64_t steady_us) const noexcept
  {
    return !rejected && received > 0 && steady_us >= received && steady_us - received <= budget &&
           SourceTimeGuard::fresh(stamp, stamp, wall_us, limit);
  }

  bool rejected{false};
  std::uint64_t stamp{0};
  std::int64_t received{0}, budget{0}, limit{0};
};

}  // namespace pregme_control
