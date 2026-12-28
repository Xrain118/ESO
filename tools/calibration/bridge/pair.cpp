// File-only oracle for the project's ShadowObserver::attitude_sample lookup.
#include "pregme_core/sample_history.hpp"
#include <iostream>
int main() {
  std::uint64_t tolerance, stamp;
  std::int64_t timeout, received;
  char kind;
  if (!(std::cin >> tolerance >> timeout)) return 1;
  pregme::SampleHistory<int> torque;
  while (std::cin >> kind >> stamp >> received) {
    if (kind == 'T') {
      if (!torque.record(0, stamp, received)) return 2;
    } else if (kind == 'W') {
      const auto *p = torque.aligned(stamp, received, tolerance, timeout);
      std::cout << stamp << ' ' << (p ? p->sample : 0) << '\n';
    } else return 3;
  }
  return std::cin.eof() ? 0 : 4;
}
