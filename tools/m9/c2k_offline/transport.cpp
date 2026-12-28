// Offline client lab. Compiled only against the matched local sources.
// All I/O is in memory. The two clock endpoints and return delays are inputs.
#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <deque>
#include <iostream>
#include <vector>
#include <uxr/client/core/communication/communication.h>
#include <uxr/client/core/session/session.h>
#include <uxr/client/core/session/write_access.h>
#include <uxr/client/util/time.h>
#include <ucdr/microcdr.h>
#include "profile/transport/stream_framing/stream_framing_protocol.h"
#include "Timesync.hpp"
#include "on_time.inc"

using I = std::int64_t;
using Pub = uORB::PublicationMulti<timesync_status_s>;
static I now_us;
extern "C" uint64_t hrt_absolute_time() {return now_us;}

struct Exchange {
  I start, finish, tx, observation, estimate, rtt;
};
static Time_t time_field(I t) {
  Time_t result{};
  result.seconds = static_cast<int32_t>(t / 1000000);
  result.nanoseconds = static_cast<uint32_t>((t % 1000000)*1000);
  return result;
}

struct Lab {
  uxrCommunication comm{};
  uxrSession session{};
  Timesync filter{2};
  std::deque<Exchange> due;
  std::array<uint8_t, 32> response{};
  std::vector<I> origins;
  std::vector<size_t> payloads, framed;
  I overshoot{};

  Lab() {
    comm.instance = this;
    comm.mtu = 512;
    comm.send_msg = send;
    comm.recv_msg = receive;
    uxr_init_session(&session, &comm, 1);
    uxr_set_time_callback(&session, on_time, &filter);
  }
  void seed(const Exchange & prior) {
    // Known converged state for this fixture, not the missing true filter history.
    now_us = prior.start-1000000;
    for (int i = 0; i < 500; ++i) {
      now_us += 1500;
      filter.update(now_us, (now_us-500-prior.estimate)*1000, (now_us-1000)*1000);
    }
    assert(filter.sync_converged());
    Pub::count = 0;
  }
  static size_t count(void * p, const uint8_t *, size_t n, uint8_t *) {
    *static_cast<size_t *>(p) += n;
    return n;
  }
  static bool send(void * p, const uint8_t * bytes, size_t size) {
    Lab & l = *static_cast<Lab *>(p);
    l.payloads.push_back(size);
    uxrFramingIO io{};
    uxr_init_framing_io(&io, 1);
    uint8_t error = 0;
    size_t total = 0;
    assert(uxr_write_framed_msg(&io, count, &total, bytes, size, 0, &error) == size);
    l.framed.push_back(total);
    if (size == 16 && bytes[4] == 14) {
      TIMESTAMP_Payload value{};
      ucdrBuffer b;
      ucdr_init_buffer(&b, const_cast<uint8_t *>(bytes)+8, 8);
      assert(uxr_deserialize_TIMESTAMP_Payload(&b, &value));
      const auto & t = value.transmit_timestamp;
      l.origins.push_back(I(t.seconds)*1000000+t.nanoseconds/1000);
      assert(l.origins.back() == now_us);
    }
    return true;
  }
  static bool receive(void * p, uint8_t ** data, size_t * size, int timeout_ms) {
    Lab & l = *static_cast<Lab *>(p);
    I deadline = now_us + 1000LL*timeout_ms + l.overshoot;
    if (l.due.empty() || l.due.front().finish > deadline) {
      now_us = deadline;
      return false;
    }
    auto x = l.due.front();
    l.due.pop_front();
    assert(now_us <= x.finish);
    now_us = x.finish;
    // Distinguish receive/transmit values by 17 us so a swapped callback fails.
    TIMESTAMP_REPLY_Payload reply{};
    reply.transmit_timestamp = time_field(x.tx);
    reply.receive_timestamp = time_field(x.tx-17);
    reply.originate_timestamp = time_field(x.start);
    l.response = {0x81, 0, 0, 0, 15, 1, 24, 0};
    ucdrBuffer buf;
    ucdr_init_buffer(&buf, l.response.data()+8, 24);
    assert(uxr_serialize_TIMESTAMP_REPLY_Payload(&buf, &reply));
    *data = l.response.data(); *size = l.response.size();
    return true;
  }
  void verify(const Exchange & x) {
    auto & m = Pub::latest;
    assert(m.source_protocol == 2 && m.remote_timestamp == uint64_t(x.tx));
    assert(m.observed_offset == x.observation && m.round_trip_time == x.rtt);
    assert(m.timestamp == uint64_t(x.finish));
    assert(filter.sync_converged());
  }
  void report(const char * stage, int called, int reply, int rc, I before) {
    std::cout << stage << ',' << called << ',' << reply << ',' << rc << ',' << now_us << ','
              << (reply ? Pub::latest.round_trip_time : 0) << ',' << filter.sync_converged()
              << ',' << (filter.offset()-before) << ',' << payloads.back() << ','
              << framed.back() << '\n';
  }
};

int main() {
  std::array<Exchange, 30> points{};
  for (auto & x : points) {
    if (!(std::cin >> x.start >> x.finish >> x.tx >> x.observation >> x.estimate >> x.rtt)) return 2;
    assert(x.finish-x.start == x.rtt);
  }
  const auto & a = points[27];
  const auto & b = points[28];
  const auto & c = points[29];
  assert(b.start < a.finish && a.rtt == 10304 && b.rtt == 7978);
  std::cout << "test,request,reply,sync_return,finish_fc_us,rtt_us,converged,"
               "synthetic_filter_step_us,latest_send_xrce_bytes,latest_send_framed_bytes\n";
  // Test the time callback wiring and integer inversion for all 30 replies.
  for (int i = 0; i < 30; ++i) {
    Lab l;
    auto x = points[i];
    l.seed(x);
    l.due.push_back(x);
    now_us = x.start;
    auto before = l.filter.offset();
    l.overshoot = 500;  // A scheduler can return slightly after a nominal timeout.
    assert(uxr_sync_session(&l.session, 10));
    l.verify(x);
    assert(l.origins.size() == 1 && Pub::count == 1);
    if (x.rtt >= 10000) assert(l.filter.offset() == before);
    l.report("independent_callback", i+1, i+1, 1, before);
  }
  // Aligned synthetic poll. A late response to #28 is available while waiting for #29.
  Lab l;
  l.seed(points[26]);
  l.due = {a,b,c};
  now_us = a.start;
  I before = l.filter.offset();
  assert(!uxr_sync_session(&l.session, 10));
  assert(now_us == a.start+10000 && now_us < b.start && Pub::count == 0);
  l.report("deadline", 28, 0, 0, before);
  now_us = b.start;
  assert(uxr_sync_session(&l.session, 10));
  l.verify(a);
  assert(Pub::count == 1 && l.filter.offset() == before);
  l.report("late_reply", 29, 28, 1, before);
  assert(c.start-now_us > 1000000 && c.start-b.finish < 1000000);
  before = l.filter.offset();
  now_us = b.finish;
  (void)uxr_run_session_timeout(&l.session, 0);
  l.verify(b);
  assert(Pub::count == 2);
  l.report("ordinary_poll", 0, 29, -1, before);
  before = l.filter.offset();
  now_us = c.start;
  assert(uxr_sync_session(&l.session, 10));
  l.verify(c);
  assert(Pub::count == 3 && l.origins == std::vector<I>({a.start,b.start,c.start}));
  l.report("next_exchange", 30, 30, 1, before);

  // Size-control example only. The recorded window did not capture UART frames.
  Lab frame;
  uint8_t storage[2048]{};
  const auto id = uxr_create_output_best_effort_stream(&frame.session, storage, sizeof(storage));
  int k = 0;
  for (uint32_t size : {40,61,64,28,28,49,216}) {
    ucdrBuffer buf;
    auto req = uxr_prepare_output_stream(&frame.session, id, uxr_object_id(++k, UXR_DATAWRITER_ID),
                                          &buf, size);
    assert(req != UXR_INVALID_REQUEST_ID && ucdr_buffer_remaining(&buf) >= size);
    std::memset(buf.iterator, 0, size);
  }
  uxr_flash_output_streams(&frame.session);
  assert(frame.payloads.size() == 1 && frame.payloads[0] == 552 && frame.framed[0] >= 559);
  frame.report("zero_filled_size_control", 0, 0, -1, 0);
}
