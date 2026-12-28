#include <chrono>
#include <cmath>
#include <iostream>
#include <gtest/gtest.h>

#include "pregme_control/shadow_observer.hpp"
#include "../../pregme_core/test/data/position_eso_golden.hpp"

namespace
{
using namespace pregme;

pregme_control::ShadowObserver observer()
{
  pregme_control::ShadowConfig cfg{};
  // 共用接口的非 Tri 标定故意采用另一套尺度，分段只允许使用 M3 的原生输入。
  cfg.calibration = {2, {2, 0, 0, 0, 3, 0, 0, 0, 4}, 19.6133, 4};
  cfg.position = cfg.attitude = {{0.1, 0.1, 0.1}, {0.5, 0.5, 0.5}, 0.5, 5, 0.001, 0.15};
  cfg.match_tolerance_us = 60000;
  cfg.input_timeout_ns = 150000000;
  cfg.tri_position = TriPositionConfig{cfg.position,
    {{3, 3, 3}, {0.05, 0.05, 0.05}, {1, 1, 1}}, {5, 5, 5},
    {{3, 3, 3}, {3, 3, 3}}, 7.72};
  return pregme_control::ShadowObserver(cfg);
}

std::uint32_t feed(
  pregme_control::ShadowObserver & shadow, InputState & x, std::uint64_t s,
  std::uint64_t t, std::array<float, 3> thrust = {})
{
  const auto now = static_cast<std::int64_t>(s) * 1000;
  x.local_position_timestamp_sample_us = s;
  x.reference_timestamp_us = t;
  shadow.record_reference(x, now);
  shadow.record_thrust(thrust, s - 20, now);
  shadow.record_torque({}, s - 10, now);
  return shadow.observe_position(x, now);
}

TEST(TriShadow, GoldenPositionAfterWireConversion)
{
  auto shadow = observer();
  InputState x{};
  double worst{};
  for (const auto & row : test_data::kPositionEsoSamples) {
    std::array<float, 3> thrust{};
    for (int i = 0; i < 3; ++i) {
      x.velocity_ned[i] = static_cast<float>(row.y[i]);
      thrust[i] = static_cast<float>((row.u[i] - (i == 2 ? 9.80665 : 0.0)) / 24.5);
    }
    ASSERT_EQ(feed(shadow, x, row.timestamp_us, row.timestamp_us - 100, thrust), FaultNone);
    const auto & u = shadow.position().update;
    ASSERT_TRUE(u.valid);
    ASSERT_EQ(static_cast<int>(u.status), row.status);
    ASSERT_EQ(u.integrated, row.integrated);
    ASSERT_EQ(shadow.position().actuation_sample_us, row.timestamp_us - 20);
    const auto check = [&](const Vector3d & v, const double * expected) {
        for (int i = 0; i < 3; ++i) {
          const double error = std::abs(static_cast<float>(v[i]) - expected[i]);
          EXPECT_LE(error, 1e-5 + 1e-6 * std::abs(expected[i])) << row.timestamp_us;
          worst = std::max(worst, error);
        }
      };
    check(u.estimate.h, row.h);
    check(u.estimate.innovation, row.innovation);
    check(u.estimate.disturbance_hat, row.disturbance_hat);
  }
  EXPECT_EQ(shadow.update_count(), 1200U);
  EXPECT_FALSE(shadow.attitude().update.valid);
  std::cout << "tri_wire_worst=" << worst << '\n';
}

TEST(TriShadow, NoFutureNoDuplicateNoStaleNoCrossGap)
{
  auto shadow = observer();
  InputState x{};
  EXPECT_EQ(feed(shadow, x, 100000, 100001), FaultObserverTiming);
  ASSERT_EQ(feed(shadow, x, 110000, 100001), FaultNone);
  ASSERT_TRUE(shadow.tracking());
  EXPECT_EQ(feed(shadow, x, 120000, 100001), FaultNone);
  EXPECT_EQ(shadow.position().timestamp_sample_us, 110000U);
  shadow.expire(250000001);
  EXPECT_FALSE(shadow.tracking());
  EXPECT_EQ(feed(shadow, x, 300000, 239999), FaultObserverTiming);
  EXPECT_EQ(feed(shadow, x, 310000, 250000), FaultNone);
  EXPECT_EQ(feed(shadow, x, 310999, 260000), FaultObserverTiming);
  EXPECT_FALSE(shadow.tracking());
  x.position_ned[0] = 3;
  EXPECT_EQ(feed(shadow, x, 320000, 270000), FaultPositionEnvelope);
  EXPECT_FALSE(shadow.tracking());
  x.position_ned[0] = 0;
  x.velocity_ned[0] = 2;
  ASSERT_EQ(feed(shadow, x, 330000, 280000), FaultNone);
  EXPECT_EQ(shadow.position().update.estimate.h[0], 2);
  EXPECT_EQ(shadow.position().dt_s, 0);
  shadow.reset();
  EXPECT_FALSE(shadow.tracking());
  EXPECT_EQ(shadow.observe_position(x, 340000000), FaultObserverTiming);
}

TEST(TriShadow, Budget)
{
  auto shadow = observer();
  InputState x{};
  const auto start = std::chrono::steady_clock::now();
  constexpr int n = 200000;
  std::uint32_t faults{};
  for (int i = 1; i <= n; ++i) {
    const auto stamp = i * 10000ULL;
    faults |= feed(shadow, x, stamp, stamp - 100, {0.01F, -0.01F, -0.4F});
  }
  const double mean = std::chrono::duration<double, std::micro>(
    std::chrono::steady_clock::now() - start).count() / n;
  EXPECT_EQ(faults, FaultNone);
  EXPECT_EQ(shadow.update_count(), n - 1U);
  std::cout << "tri_shadow_mean_us=" << mean << '\n';
  EXPECT_LT(mean, 50);
}
}  // namespace
