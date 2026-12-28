// File-only D4 oracle compiled against the frozen D0 headers.
#include "pregme_control/source_time_guard.hpp"
#include "pregme_core/timestamp_tracker.hpp"
#include <array>
#include <iostream>

int main() {
  using namespace pregme_control;
  using namespace pregme;
  SourceTimeGuard guard;
  std::array<TimestampTracker, 8> high{};
  std::array<SourceSampleTime, 8> cache{};
  std::int64_t w,b,observed,estimated,limit;
  std::uint64_t stamp,pub,remote;
  int id,protocol;
  std::uint32_t rtt;
  bool trusted=false;
  while (std::cin>>id>>w>>b>>stamp>>pub>>limit>>remote>>observed>>estimated>>rtt>>protocol) {
    if (id<0 || id>9) return 2;
    const char *result="-";
    if (id==8) {
      if (protocol==2) guard.observe(w,b,pub,remote,observed,estimated,rtt);
      else guard.reset();
    }
    const bool previous=trusted;
    trusted=guard.trusted(w,b);
    if (id<8) {
      auto &time=cache[id];
      auto &tracker=high[id];
      if (!trusted) result="untrusted";
      else if (stamp && stamp==tracker.high_water_us()) result="duplicate";
      else if (!guard.in_epoch(stamp) || !SourceTimeGuard::fresh(stamp,pub,w,limit)) {
        time.rejected=true;
        result="reject";
      } else if (timestamp_is_new(tracker.observe(stamp))) {
        time.accept(stamp,w,b,limit);
        result="accept";
      } else {
        result="regression";
        if (id==3) {guard.reset();trusted=false;}
      }
    }
    if (previous && !trusted) {high={};cache={};}
    std::cout << trusted << ' ' << result << ' ' << (id<8 && cache[id].current(w,b) && !high[id].fault_latched()) << '\n';
  }
  return std::cin.eof()?0:1;
}
