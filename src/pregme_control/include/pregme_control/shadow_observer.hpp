#pragma once

#include <array>
#include <cstdint>

#include "pregme_core/eso.hpp"
#include "pregme_core/known_input.hpp"

namespace pregme_control
{

struct ShadowConfig {
  pregme::ActuationCalibration calibration{};
  pregme::EsoConfig position{};
  pregme::EsoConfig attitude{};
  std::uint64_t match_tolerance_us{};
  std::int64_t input_timeout_ns{};
};

[[nodiscard]] bool is_valid(const ShadowConfig & config) noexcept;

struct ShadowEstimate {
  pregme::EsoUpdate update{};
  std::uint64_t timestamp_sample_us{};
  double dt_s{};
  std::uint64_t actuation_sample_us{};
  std::uint64_t orientation_sample_us{};
};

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
  struct History {
    struct Entry {
      Value value{};
      std::uint64_t sample{};
      std::int64_t receipt{};
    };
    std::array<Entry, 64> entries{};
    std::size_t next{};
    std::size_t count{};

    void record(const Value & value, std::uint64_t stamp, std::int64_t received) noexcept
    {
      entries[next] = {value, stamp, received};
      next = (next + 1) % entries.size();
      if (count < entries.size()) {
        ++count;
      }
    }

    const Entry * aligned(
      std::uint64_t stamp, std::int64_t now, std::uint64_t tolerance,
      std::int64_t timeout) const noexcept
    {
      for (std::size_t i = 1; i <= count; ++i) {
        const auto & entry = entries[(next + entries.size() - i) % entries.size()];
        if (entry.sample <= stamp) {
          return stamp - entry.sample <= tolerance && now - entry.receipt <= timeout ?
                 &entry : nullptr;
        }
      }
      return nullptr;
    }

    std::int64_t latest_receipt() const noexcept
    {
      return count == 0 ? 0 : entries[(next + entries.size() - 1) % entries.size()].receipt;
    }

    void clear() noexcept {count = 0;}
  };

  struct Channel {
    pregme::VariableGainEso observer;
    ShadowEstimate estimate{};
    std::int64_t last_observation_receipt{};

    void reset(pregme::EsoStatus reason = pregme::EsoStatus::NeedsReset) noexcept;
  };

  void update(
    Channel & channel, const std::array<float, 3> & observation,
    const pregme::Vector3d & input, std::uint64_t stamp, std::uint64_t actuation_stamp,
    std::uint64_t orientation_stamp = 0) noexcept;
  void invalidate(Channel & channel, pregme::EsoStatus reason) noexcept;

  ShadowConfig config_;
  Channel position_;
  Channel attitude_;
  History<std::array<float, 4>> orientation_;
  History<std::array<float, 3>> thrust_;
  History<std::array<float, 3>> torque_;
  std::uint32_t update_count_{};
  std::uint32_t fault_count_{};
};

}  // namespace pregme_control
