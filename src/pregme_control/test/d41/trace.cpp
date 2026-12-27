#include "trace.hpp"
#include <fcntl.h>
#include <openssl/evp.h>
#include <sys/random.h>
#include <sys/resource.h>
#include <unistd.h>

namespace d41
{
void Event::pack(Packet & p) const noexcept
{
  p.size = 0;
  p.put(seq); p.put(epoch); p.put(clear_id); p.put(high); p.put(epoch_floor); p.put(floor);
  p.put(steady); p.put(wall); p.put(request);
  p.put(mask); p.put(flags); p.put(reset_flags); p.put(resets); p.put(faults);
  p.put(updates); p.put(history);
  p.put(topic); p.put(mode); p.put(decision); p.put(clear);
  p.put(trusted); p.put(gated); p.put(running); p.put(attempted); p.put(request_present);
  if (attempted) {
    static_assert(sizeof(Sample) == 32);
    p.put(step.samples);
    p.put(step.known); p.put(step.held_known); p.put(step.before);
    p.put(step.after); p.put(step.innovation); p.put(step.disturbance);
    p.put(step.dt); p.put(step.status); p.put(step.computed); p.put(step.integrated);
  }
  p.append(raw.bytes, raw.size);
}

Recorder::Recorder(const char * path, const std::string & digest, int64_t mode,
  const char * layout, bool stall_for_test) noexcept : stall_(stall_for_test)
{
  if (!path || digest.size() != 64) {return;}
  char id[16];
  if (getrandom(id, sizeof(id), GRND_NONBLOCK) != sizeof(id)) {return;}
  header_.append("D41LE001", 8);
  header_.append(id, sizeof(id));
  header_.append("synthetic_test_only", 19);
  header_.append("steady+agent_us", 15);
  header_.append(digest.data(), 64);
  header_.append(layout, 64);
  header_.put(uint8_t(mode));
  header_.put(uint32_t(getpid()));
  try {
    ring_.reset(new Packet[capacity]());
    fd_ = open(path, O_CREAT | O_EXCL | O_WRONLY | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd_ >= 0) {writer_ = std::thread(&Recorder::drain, this);}
  } catch (...) {
    if (fd_ >= 0) {close(fd_); fd_ = -1;}
  }
}
Recorder::~Recorder()
{
  stop_.store(true, std::memory_order_release);
  if (writer_.joinable()) {writer_.join();}
  if (fd_ >= 0) {close(fd_);}
}

void Recorder::push(const Event & e) noexcept
{
  if (fd_ < 0) {return;}
  ++total_;
  const auto h = head_.load(std::memory_order_relaxed);
  const auto depth = h - tail_.load(std::memory_order_acquire);
  if (depth == capacity) {++dropped_; return;}
  auto & p = ring_[h % capacity];
  e.pack(p);
  if (p.size > sizeof(p.bytes)) {++dropped_; return;}
  if (peak_ <= depth) {peak_ = depth + 1;}
  head_.store(h + 1, std::memory_order_release);
}

void Recorder::drain() noexcept
{
  setpriority(PRIO_PROCESS, 0, 10);
  using Digest = std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)>;
  Digest md(EVP_MD_CTX_new(), EVP_MD_CTX_free);
  if (!md || EVP_DigestInit_ex(md.get(), EVP_sha256(), nullptr) != 1) {return;}
  auto emit = [&](const void * data, size_t n) {
      return EVP_DigestUpdate(md.get(), data, n) == 1 &&
             write(fd_, data, n) == static_cast<ssize_t>(n);
    };
  if (!emit(header_.bytes, header_.size)) {return;}
  uint64_t t = 0;
  char batch[65536];
  for (;;) {
    const bool stop = stop_.load(std::memory_order_acquire);
    const auto h = head_.load(std::memory_order_acquire);
    if (stop && t == h) {break;}
    if (t == h || (stall_ && !stop)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(4));
      continue;
    }
    size_t n = 0;
    while (t < h) {
      const auto & p = ring_[t % capacity];
      if (n + sizeof(p.size) + p.size > sizeof(batch)) {break;}
      std::memcpy(batch + n, &p.size, sizeof(p.size));
      n += sizeof(p.size);
      std::memcpy(batch + n, p.bytes, p.size);
      n += p.size;
      ++t;
    }
    if (!emit(batch, n)) {return;}  // No valid footer on an I/O failure.
    tail_.store(t, std::memory_order_release);
  }
  const uint64_t counts[]{total_, t, dropped_, peak_};
  unsigned char hash[32];
  if (emit("D41END01", 8) && emit(counts, sizeof(counts)) &&
    EVP_DigestFinal_ex(md.get(), hash, nullptr) == 1)
  {
    if (write(fd_, hash, sizeof(hash)) == sizeof(hash)) {fsync(fd_);}
  }
}
}  // namespace d41
