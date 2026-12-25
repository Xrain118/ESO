#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace pregme
{

// 定长环形缓冲区。重复、倒退的样本不能覆盖已接受的值，也不刷新接收时间。
template<typename Value, std::size_t Capacity = 64>
class SampleHistory
{
  static_assert(Capacity > 0, "历史容量必须大于零");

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

  // 只匹配不晚于测量时刻的最新输入，采样时间及窗口均为 PX4 微秒。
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

  // 接收时刻和超时预算统一采用稳态时钟纳秒，不能和采样时间互减。
  const Entry * aligned(
    std::uint64_t stamp, std::int64_t now, std::uint64_t tolerance,
    std::int64_t timeout) const noexcept
  {
    const auto * entry = aligned(stamp, tolerance);
    if (!entry || entry->receipt <= 0 || now < entry->receipt || now - entry->receipt > timeout) {
      return nullptr;
    }
    return entry;
  }

  // 查找严格晚于 stamp 的首个变化点，供按输入分段的调用者使用。
  std::uint64_t next_after(std::uint64_t stamp, std::uint64_t end) const noexcept
  {
    auto next = end;
    for (std::size_t i = 1; i <= count_; ++i) {
      const auto t = entries_[(next_ + Capacity - i) % Capacity].sample;
      if (t > stamp && t < next) {next = t;}
    }
    return next;
  }

  std::uint64_t latest_sample() const noexcept {return count_ ? newest().sample : 0;}
  std::int64_t latest_receipt() const noexcept {return count_ ? newest().receipt : 0;}
  void clear() noexcept {next_ = count_ = 0;}

private:
  const Entry & newest() const noexcept {return entries_[(next_ + Capacity - 1) % Capacity];}
  std::array<Entry, Capacity> entries_{};
  std::size_t next_{};
  std::size_t count_{};
};

}  // namespace pregme
