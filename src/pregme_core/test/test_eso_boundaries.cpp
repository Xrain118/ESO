#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>

#include <gtest/gtest.h>

#include "pregme_core/eso.hpp"

namespace
{

pregme::EsoConfig valid_config()
{
  return pregme::EsoConfig{{0.1, 0.1, 0.1}, {0.5, 0.5, 0.5}, 0.5, 5.0, 0.005, 0.02};
}

constexpr pregme::Vector3d kY{{0.3, -0.2, 0.1}};
constexpr pregme::Vector3d kU{{0.0, 0.1, -0.1}};

void expect_fault_and_latch(
  pregme::VariableGainEso & observer, const pregme::EsoStatus expected,
  const pregme::Vector3d & y, const pregme::Vector3d & u, const std::uint64_t timestamp)
{
  const pregme::EsoUpdate fault = observer.update(y, u, timestamp);
  EXPECT_EQ(fault.status, expected);
  EXPECT_FALSE(fault.valid);
  EXPECT_FALSE(fault.integrated);
  EXPECT_TRUE(observer.needs_reset());
  const pregme::EsoUpdate latched = observer.update(kY, kU, timestamp + 10000U);
  EXPECT_EQ(latched.status, pregme::EsoStatus::NeedsReset);
  EXPECT_FALSE(latched.valid);
}

}  // namespace

TEST(EsoBoundaries, ZeroTimestampAndRegressionLatch)
{
  pregme::VariableGainEso zero(valid_config());
  expect_fault_and_latch(zero, pregme::EsoStatus::InvalidZeroTimestamp, kY, kU, 0U);

  pregme::VariableGainEso regression(valid_config());
  ASSERT_EQ(regression.update(kY, kU, 1000000U).status, pregme::EsoStatus::Initialized);
  expect_fault_and_latch(
    regression, pregme::EsoStatus::TimestampRegression, kY, kU, 999999U);
}

TEST(EsoBoundaries, DuplicateReturnsCacheWithoutConsumingPayload)
{
  pregme::VariableGainEso observer(valid_config());
  const pregme::EsoUpdate initial = observer.update(kY, kU, 1000000U);
  pregme::Vector3d invalid_y = kY;
  invalid_y[0] = std::numeric_limits<double>::quiet_NaN();
  const pregme::EsoUpdate duplicate = observer.update(invalid_y, kU, 1000000U);
  EXPECT_EQ(duplicate.status, pregme::EsoStatus::Duplicate);
  EXPECT_TRUE(duplicate.valid);
  EXPECT_FALSE(duplicate.integrated);
  EXPECT_EQ(duplicate.estimate.h, initial.estimate.h);
}

TEST(EsoBoundaries, PeriodWindowIsInclusiveAndOutOfRangeLatches)
{
  for (const std::uint64_t increment : {5000U, 20000U}) {
    pregme::VariableGainEso observer(valid_config());
    ASSERT_TRUE(observer.update(kY, kU, 1000000U).valid);
    const pregme::EsoUpdate update = observer.update(kY, kU, 1000000U + increment);
    EXPECT_EQ(update.status, pregme::EsoStatus::Integrated);
    EXPECT_TRUE(update.integrated);
  }
  for (const std::uint64_t increment : {4000U, 21000U}) {
    pregme::VariableGainEso observer(valid_config());
    ASSERT_TRUE(observer.update(kY, kU, 1000000U).valid);
    expect_fault_and_latch(
      observer, pregme::EsoStatus::DtOutOfRange, kY, kU, 1000000U + increment);
  }
}

TEST(EsoBoundaries, NonfiniteInputLatchesAndResetRecovers)
{
  pregme::VariableGainEso observer(valid_config());
  ASSERT_TRUE(observer.update(kY, kU, 1000000U).valid);
  pregme::Vector3d nan_y = kY;
  nan_y[1] = std::numeric_limits<double>::quiet_NaN();
  expect_fault_and_latch(
    observer, pregme::EsoStatus::NonfiniteInput, nan_y, kU, 1010000U);
  observer.reset();
  const pregme::EsoUpdate recovered = observer.update(kY, kU, 2000000U);
  EXPECT_EQ(recovered.status, pregme::EsoStatus::Initialized);
  EXPECT_EQ(recovered.estimate.h, kY);

  pregme::VariableGainEso infinity(valid_config());
  pregme::Vector3d inf_u = kU;
  inf_u[2] = std::numeric_limits<double>::infinity();
  expect_fault_and_latch(
    infinity, pregme::EsoStatus::NonfiniteInput, kY, inf_u, 1000000U);
}

TEST(EsoBoundaries, InvalidConfigurationsNeverIntegrate)
{
  std::array<pregme::EsoConfig, 9> invalid{};
  invalid.fill(valid_config());
  invalid[0].epsilon[0] = 1.0;
  invalid[1].epsilon[1] = 0.0;
  invalid[2].alpha[2] = 0.0;
  invalid[3].w = 0.0;
  invalid[4].d = -1.0;
  invalid[5].minimum_period_s = 0.0;
  invalid[6].maximum_period_s = invalid[6].minimum_period_s;
  invalid[7].alpha[0] = std::numeric_limits<double>::quiet_NaN();
  invalid[8].maximum_period_s = std::numeric_limits<double>::infinity();
  for (const auto & config : invalid) {
    pregme::VariableGainEso observer(config);
    EXPECT_FALSE(observer.configuration_valid());
    EXPECT_EQ(
      observer.update(kY, kU, 1000000U).status,
      pregme::EsoStatus::InvalidConfiguration);
    observer.reset();
    EXPECT_EQ(
      observer.update(kY, kU, 1010000U).status,
      pregme::EsoStatus::InvalidConfiguration);
  }
}

TEST(EsoBoundaries, ExtremeFiniteValuesRemainFinite)
{
  pregme::EsoConfig config = valid_config();
  config.alpha = {1.0, 1.0, 1.0};
  config.epsilon = {0.25, 0.25, 0.25};
  pregme::VariableGainEso observer(config);
  const pregme::Vector3d positive{{1.0e300, 1.0e300, 1.0e300}};
  const pregme::Vector3d negative{{-1.0e300, -1.0e300, -1.0e300}};
  ASSERT_TRUE(observer.update(positive, {}, 1000000U).valid);
  const pregme::EsoUpdate update = observer.update(negative, {}, 1010000U);
  ASSERT_TRUE(update.valid);
  for (std::size_t axis = 0; axis < 3; ++axis) {
    EXPECT_TRUE(std::isfinite(update.estimate.h[axis]));
    EXPECT_TRUE(std::isfinite(update.estimate.innovation[axis]));
    EXPECT_TRUE(std::isfinite(update.estimate.disturbance_hat[axis]));
  }
}

TEST(EsoPerformance, TwoHundredThousandUpdatesMeetAverageBudget)
{
  static_assert(sizeof(pregme::VariableGainEso) <= 256, "ESO state size regression");
  pregme::VariableGainEso observer(valid_config());
  std::uint64_t timestamp = 1000000U;
  ASSERT_TRUE(observer.update(kY, kU, timestamp).valid);
  std::chrono::nanoseconds worst{0};
  const auto total_start = std::chrono::steady_clock::now();
  volatile std::uint64_t status_sink = 0U;
  constexpr std::size_t iterations = 200000U;
  for (std::size_t index = 0; index < iterations; ++index) {
    timestamp += 10000U;
    const auto start = std::chrono::steady_clock::now();
    const pregme::EsoUpdate update = observer.update(kY, kU, timestamp);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    worst = std::max(worst, std::chrono::duration_cast<std::chrono::nanoseconds>(elapsed));
    status_sink += static_cast<std::uint8_t>(update.status);
  }
  const auto total = std::chrono::steady_clock::now() - total_start;
  const double average_us =
    std::chrono::duration<double, std::micro>(total).count() / static_cast<double>(iterations);
  const double worst_us = std::chrono::duration<double, std::micro>(worst).count();
  EXPECT_GT(status_sink, 0U);
  EXPECT_LT(average_us, 5.0);
  std::cout << "ESO performance average_us=" << average_us << " worst_us=" << worst_us <<
    " sizeof(VariableGainEso)=" << sizeof(pregme::VariableGainEso) <<
    " sizeof(EsoEstimate)=" << sizeof(pregme::EsoEstimate) << '\n';
}
