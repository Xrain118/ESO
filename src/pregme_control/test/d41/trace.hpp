#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>

namespace d41
{
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && sizeof(bool) == 1 &&
  std::numeric_limits<float>::is_iec559 && std::numeric_limits<double>::is_iec559);
static_assert(std::atomic<uint64_t>::is_always_lock_free && std::atomic<bool>::is_always_lock_free);
using Vec = std::array<double, 3>;
enum Decision : uint8_t {
  Untrusted, Duplicate, Zero, Epoch, AfterPublication, Future, Old, Regression,
  Accepted, Pending, Trusted, SyncRejected, Initialized, Integrated, Failed, Tick, Mode, Rejected
};
enum Clear : uint8_t {None, Switch, Lost, Gate, Expired, Observation};
struct Packet {
  uint32_t size{};
  char bytes[2048];
  void append(const void * src, size_t n) noexcept
  {
    if (n > sizeof(bytes) || size > sizeof(bytes) - n) {size = sizeof(bytes) + 1; return;}
    std::memcpy(bytes + size, src, n);
    size += n;
  }
  template<class T> void put(const T & x) noexcept
  {
    static_assert(std::is_trivially_copyable_v<T>);
    append(&x, sizeof(x));
  }
  void put(const std::string & x) noexcept
  {
    put(uint32_t(x.size()));
    append(x.data(), x.size());
  }
};

struct Sample {
  uint64_t stamp{};
  int64_t received{}, budget{}, limit{};
  template<class T> void set(const T & t) noexcept
  {stamp = t.stamp; received = t.received; budget = t.budget; limit = t.limit;}
};
struct Step {
  std::array<Sample, 6> samples{};
  Vec known{}, held_known{}, before{}, after{}, innovation{}, disturbance{};
  double dt{};
  uint8_t status{255};
  bool computed{}, integrated{};
};
struct Event {
  uint64_t seq{}, epoch{}, clear_id{}, high{}, epoch_floor{}, floor{};
  int64_t steady{}, wall{}, request{};
  uint32_t mask{}, flags{}, reset_flags{}, resets{}, faults{}, updates{}, history{};
  uint8_t topic{}, mode{};
  Decision decision{};
  Clear clear{};
  bool trusted{}, gated{}, running{}, attempted{}, request_present{};
  Step step{};
  Packet raw;
  void pack(Packet & p) const noexcept;
};
inline thread_local Event event;
class Recorder {
public:
  static constexpr uint64_t capacity = 4096;
  Recorder(const char * path, const std::string & digest, int64_t mode,
    const char * layout, bool stall_for_test = false) noexcept;
  ~Recorder();
  void push(const Event & e) noexcept;
  Recorder(const Recorder &) = delete;
  Recorder & operator=(const Recorder &) = delete;
private:
  void drain() noexcept;
  std::unique_ptr<Packet[]> ring_;
  alignas(64) std::atomic<uint64_t> head_{};
  alignas(64) std::atomic<uint64_t> tail_{};
  std::atomic<bool> stop_{};
  std::thread writer_;
  uint64_t total_{}, dropped_{}, peak_{};
  int fd_{-1};
  bool stall_{};
  Packet header_{};
};

}  // namespace d41
