#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace pregme
{
// Fixed storage. Duplicate/regressing input cannot replace a previously accepted sample.
template<typename Value, std::size_t Capacity = 64>
class SampleHistory
{
public:
  struct Entry {
    Value value{};
    std::uint64_t sample{};
    std::int64_t receipt{};
  };
  bool record(const Value & value, std::uint64_t stamp, std::int64_t received = 0) noexcept
  {
    if (stamp == 0 || (count_ && stamp <= newest().sample)) {return false;}
    entries_[next_] = {value, stamp, received};
    next_ = (next_ + 1) % Capacity;
    if (count_ < Capacity) {++count_;}
    return true;
  }
  const Entry * aligned(std::uint64_t stamp, std::uint64_t tolerance) const noexcept
  {
    for (std::size_t i = 1; i <= count_; ++i) {
      const auto & entry = entries_[(next_ + Capacity - i) % Capacity];
      if (entry.sample <= stamp) {
        return stamp - entry.sample <= tolerance ? &entry : nullptr;
      }
    }
    return nullptr;
  }
  const Entry * aligned(
    std::uint64_t stamp, std::int64_t now, std::uint64_t tolerance,
    std::int64_t timeout) const noexcept
  {
    const auto * entry = aligned(stamp, tolerance);
    return entry && now >= entry->receipt && now - entry->receipt <= timeout ? entry : nullptr;
  }
  // First change strictly after stamp; used to split an elapsed integration interval.
  std::uint64_t next_after(std::uint64_t stamp, std::uint64_t end) const noexcept
  {
    auto next = end;
    for (std::size_t i = 1; i <= count_; ++i) {
      const auto t = entries_[(next_ + Capacity - i) % Capacity].sample;
      if (t > stamp && t < next) {next = t;}
    }
    return next;
  }
  std::int64_t latest_receipt() const noexcept {return count_ ? newest().receipt : 0;}
  void clear() noexcept {next_ = count_ = 0;}
private:
  const Entry & newest() const noexcept {return entries_[(next_ + Capacity - 1) % Capacity];}
  std::array<Entry, Capacity> entries_{};
  std::size_t next_{};
  std::size_t count_{};
};
}  // namespace pregme
