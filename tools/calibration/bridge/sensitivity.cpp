// Host-only batch adapter. No ROS, transport or controller entry point.
#include <algorithm>
#include <array>
#include <cstdint>
#include "pregme_core/eso.hpp"
#include "pregme_core/known_input.hpp"

namespace {
template<class T, std::size_t N>
std::array<T, N> read_values(const double* p) {
  std::array<T, N> a{};
  std::copy_n(p, N, a.begin());
  return a;
}
}

// Private buffers from replay.py. Return -1 for config errors or 1-based failing row.
extern "C" int replay(int angular, int n, const double* p, const double* rows,
                      double* out) noexcept {
  using namespace pregme;
  const ActuationCalibration c{p[0], read_values<double,9>(p+1), p[10],
                                read_values<double,3>(p+11)};
  const EsoConfig cfg{read_values<double,3>(p+14), read_values<double,3>(p+17),
                      p[20], p[21], p[22], p[23]};
  if (!is_valid(c) || !is_valid(cfg)) return -1;
  VariableGainEso eso(cfg);
  for (int i = 0; i < n; ++i, rows += 12, out += 9) {
    if (rows[1]) eso.reset();
    const auto cmd = read_values<float,3>(rows+9);
    const auto u = angular ?
      attitude_known_input(c, read_values<float,3>(rows+2), cmd) :
      position_known_input(c, read_values<float,4>(rows+5), cmd);
    if (!u) return i+1;
    const auto result = eso.update(read_values<double,3>(rows+2), *u,
                                   static_cast<std::uint64_t>(rows[0]));
    if (!result.valid || result.integrated == bool(rows[1])) return i+1;
    std::copy_n(u->begin(), 3, out);
    std::copy_n(result.estimate.innovation.begin(), 3, out+3);
    std::copy_n(result.estimate.disturbance_hat.begin(), 3, out+6);
  }
  return 0;
}
