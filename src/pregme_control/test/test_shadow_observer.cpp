#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>

#include <gtest/gtest.h>
#include "pregme_control/shadow_observer.hpp"

namespace
{

using pregme::EsoStatus;
using pregme_control::ShadowConfig;
using pregme_control::ShadowObserver;

constexpr std::array<float, 4> level{1.F, 0.F, 0.F, 0.F};
constexpr std::array<float, 3> hover{0.F, 0.F, -0.5F};
constexpr std::array<float, 3> zero{};

ShadowConfig config()
{
  ShadowConfig cfg{};
  // 纯数学夹具，用于区分加速度、角加速度与力、力矩尺度。
  cfg.calibration = {
    2.0, {2.0, 0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 4.0}, 2.0 * 9.80665, 4.0};
  cfg.position = {{0.1, 0.1, 0.1}, {0.5, 0.5, 0.5}, 0.5, 5.0, 0.001, 0.15};
  cfg.attitude = {{1.0, 1.0, 1.0}, {0.25, 0.25, 0.25}, 0.5, 5.0, 0.001, 0.15};
  cfg.match_tolerance_us = 60000;
  cfg.input_timeout_ns = 150000000;
  return cfg;
}

TEST(ShadowObserver, RejectsEstimateOverflowBeforeStatusConversion)
{
  ShadowObserver observer(config());
  observer.record_torque(zero, 1000, 1000000);
  observer.attitude_sample(zero, 1000, 1000000);
  ASSERT_TRUE(observer.attitude().update.valid);
  observer.attitude_sample({std::numeric_limits<float>::max(), 0.F, 0.F}, 11000, 11000000);
  EXPECT_FALSE(observer.attitude().update.valid);
  EXPECT_EQ(observer.attitude().update.status, EsoStatus::NonfiniteInput);
  EXPECT_EQ(observer.attitude().timestamp_sample_us, 0U);
}

TEST(ShadowKnownInput, Px4FrdThrustCancelsDownwardGravity)
{
  auto cfg = config();
  ASSERT_TRUE(pregme_control::is_valid(cfg));
  auto u = pregme::position_known_input(cfg.calibration, level, hover);
  ASSERT_TRUE(u);
  for (double value : *u) {
    EXPECT_NEAR(value, 0.0, 1e-12);
  }
  u = pregme::position_known_input(cfg.calibration, level, zero);
  ASSERT_TRUE(u);
  EXPECT_NEAR((*u)[2], 9.80665, 1e-12);
  u = pregme::position_known_input(
    cfg.calibration, {0.70710678F, 0.F, 0.70710678F, 0.F}, hover);
  ASSERT_TRUE(u);
  EXPECT_NEAR((*u)[0], -9.80665, 1e-6);
  EXPECT_NEAR((*u)[1], 0.0, 1e-6);
  EXPECT_NEAR((*u)[2], 9.80665, 1e-6);
  cfg.calibration.mass_kg = 0.0;
  EXPECT_FALSE(pregme_control::is_valid(cfg));
  EXPECT_FALSE(pregme::position_known_input(cfg.calibration, level, hover));
}

TEST(ShadowKnownInput, SignedTorqueAndGyroscopicTerm)
{
  auto cfg = config();
  const auto u = pregme::attitude_known_input(
    cfg.calibration, {1.F, 2.F, 3.F}, {-0.5F, 0.25F, -0.125F});
  ASSERT_TRUE(u);
  EXPECT_NEAR((*u)[0], -2.0 - 6.0 / 2.0, 1e-12);
  EXPECT_NEAR((*u)[1], 1.0 + 6.0 / 3.0, 1e-12);
  EXPECT_NEAR((*u)[2], -0.5 - 2.0 / 4.0, 1e-12);
  cfg.calibration.inertia_frd_kg_m2[0] = -1.0;
  EXPECT_FALSE(pregme::attitude_known_input(cfg.calibration, zero, zero));
}

TEST(ShadowKnownInput, LateralForcesRotateFromBodyIntoNedWithoutMassRescaling)
{
  auto calibration = config().calibration;
  calibration.mass_kg = 7.0;
  const auto input = pregme::position_known_input(
    calibration, {0.70710678F, 0.F, 0.F, 0.70710678F}, {0.25F, -0.125F, -0.5F});
  ASSERT_TRUE(input);
  EXPECT_NEAR((*input)[0], 0.25 * 9.80665, 1e-6);
  EXPECT_NEAR((*input)[1], 0.50 * 9.80665, 1e-6);
  EXPECT_NEAR((*input)[2], 0.0, 1e-6);
}

TEST(ShadowKnownInput, OffDiagonalInertiaCouplesGyroscopicAcceleration)
{
  auto calibration = config().calibration;
  calibration.inertia_frd_kg_m2 = {2.0, 0.5, 0.0, 0.5, 3.0, 0.0, 0.0, 0.0, 4.0};
  const auto input = pregme::attitude_known_input(
    calibration, {1.F, 0.F, 1.F}, {0.25F, -0.5F, 0.125F});
  // 此夹具下 ω×Iω = [-0.5,-2,0.5]，各轴不能分别除以对角元。
  ASSERT_TRUE(input);
  EXPECT_NEAR((*input)[0], 1.0 + 2.0 / 23.0, 1e-12);
  EXPECT_NEAR((*input)[1], -2.0 + 15.0 / 23.0, 1e-12);
  EXPECT_NEAR((*input)[2], 0.5 - 0.125, 1e-12);
  calibration.inertia_frd_kg_m2[1] = 0.0;
  EXPECT_FALSE(pregme::attitude_known_input(calibration, zero, zero));
}

TEST(SampleHistory, MatchesPastOnlyAndDoesNotRenewDuplicatesOrReviveOverwrittenSamples)
{
  pregme::SampleHistory<int, 2> history;
  EXPECT_FALSE(history.record(0, 0, 1));
  ASSERT_TRUE(history.record(1, 100, 10));
  ASSERT_TRUE(history.record(2, 200, 20));
  EXPECT_FALSE(history.record(3, 200, 30));
  EXPECT_FALSE(history.record(4, 150, 40));
  EXPECT_EQ(history.latest_receipt(), 20);
  EXPECT_EQ(history.aligned(99, 100), nullptr);
  const auto * nearest = history.aligned(150, 20, 50, 10);
  ASSERT_NE(nearest, nullptr);
  EXPECT_EQ(nearest->value, 1);
  EXPECT_EQ(history.aligned(150, 21, 50, 10), nullptr);
  EXPECT_EQ(history.aligned(150, 9, 50, 10), nullptr);
  EXPECT_EQ(history.aligned(150, 20, 49, 10), nullptr);
  EXPECT_EQ(history.next_after(100, 300), 200U);
  ASSERT_TRUE(history.record(3, 300, 30));
  EXPECT_EQ(history.aligned(150, 100), nullptr);
  history.clear();
  EXPECT_EQ(history.aligned(300, 10), nullptr);
}

TEST(ShadowObserver, InvalidConfigurationCannotInitialize)
{
  auto cfg = config();
  cfg.match_tolerance_us = 150001;
  EXPECT_FALSE(pregme_control::is_valid(cfg));
  ShadowObserver shadow(cfg);
  shadow.record_torque(zero, 1000, 1);
  shadow.attitude_sample(zero, 1000, 2);
  EXPECT_EQ(shadow.attitude().update.status, EsoStatus::InvalidConfiguration);
  EXPECT_FALSE(shadow.attitude().update.valid);
  cfg = config();
  cfg.calibration.accel_scale_m_s2 = 0.0;
  EXPECT_FALSE(pregme_control::is_valid(cfg));
  cfg = config();
  cfg.calibration.rate_scale_rad_s2 = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(pregme_control::is_valid(cfg));
}

TEST(ShadowObserver, UsesCausalCommandAndKeepsSeparateSampleClocks)
{
  ShadowObserver shadow(config());
  shadow.record_attitude(level, 1000, 1);
  shadow.record_thrust(hover, 1000, 2);
  shadow.record_thrust(zero, 30000, 3);
  shadow.record_torque(zero, 1000, 4);

  shadow.position_sample(zero, 10000, 10);
  ASSERT_EQ(shadow.position().update.status, EsoStatus::Initialized);
  EXPECT_EQ(shadow.position().dt_s, 0.0);
  shadow.position_sample(zero, 20000, 20);
  ASSERT_EQ(shadow.position().update.status, EsoStatus::Integrated);
  EXPECT_NEAR(shadow.position().dt_s, 0.01, 1e-12);
  EXPECT_NEAR(shadow.position().update.estimate.disturbance_hat[2], 0.0, 1e-12);
  shadow.position_sample({5.F, 5.F, 5.F}, 20000, 21);
  EXPECT_EQ(shadow.update_count(), 1U);

  shadow.attitude_sample(zero, 10000, 22);
  shadow.attitude_sample(zero, 15000, 23);
  EXPECT_NEAR(shadow.attitude().dt_s, 0.005, 1e-12);
  EXPECT_EQ(shadow.update_count(), 2U);
  EXPECT_EQ(shadow.position().timestamp_sample_us, 20000U);
  EXPECT_EQ(shadow.attitude().timestamp_sample_us, 15000U);
  EXPECT_EQ(shadow.position().actuation_sample_us, 1000U);
  EXPECT_EQ(shadow.position().orientation_sample_us, 1000U);
  EXPECT_EQ(shadow.attitude().actuation_sample_us, 1000U);
  EXPECT_EQ(shadow.attitude().orientation_sample_us, 0U);
}

TEST(ShadowObserver, RejectsBadSamplesAndRestartsAfterOutage)
{
  ShadowObserver shadow(config());
  shadow.record_attitude(level, 1000, 1);
  shadow.record_thrust(hover, 1000, 2);
  shadow.record_torque(zero, 1000, 3);
  shadow.position_sample(zero, 10000, 10);
  shadow.attitude_sample(zero, 10000, 10);
  shadow.position_sample(zero, 9000, 11);
  EXPECT_EQ(shadow.position().update.status, EsoStatus::TimestampRegression);
  EXPECT_TRUE(shadow.attitude().update.valid);
  shadow.position_sample(zero, 12000, 12);
  EXPECT_EQ(shadow.position().update.status, EsoStatus::Initialized);
  shadow.attitude_sample({std::numeric_limits<float>::quiet_NaN(), 0.F, 0.F}, 12000, 13);
  EXPECT_EQ(shadow.attitude().update.status, EsoStatus::NonfiniteInput);
  shadow.expire(200000000);
  EXPECT_FALSE(shadow.position().update.valid);
  EXPECT_EQ(shadow.fault_count(), 3U);
  shadow.expire(220000000);
  EXPECT_EQ(shadow.fault_count(), 3U);
  shadow.reset();
  shadow.position_sample(zero, 13000, 230000000);
  EXPECT_FALSE(shadow.position().update.valid);
  shadow.record_attitude(level, 14000, 230000001);
  shadow.record_thrust(hover, 14000, 230000002);
  shadow.position_sample(zero, 14000, 230000003);
  EXPECT_EQ(shadow.position().update.status, EsoStatus::Initialized);
}

TEST(ShadowObserver, HoldsNewLateralCommandForwardFromMatchingObservation)
{
  ShadowObserver shadow(config());
  shadow.record_attitude(level, 10000, 1);
  shadow.record_thrust(hover, 10000, 2);
  shadow.position_sample(zero, 10000, 3);
  shadow.record_thrust({0.25F, -0.125F, -0.5F}, 15000, 4);
  shadow.position_sample(zero, 20000, 5);
  ASSERT_TRUE(shadow.position().update.integrated);
  EXPECT_EQ(shadow.position().actuation_sample_us, 15000U);
  EXPECT_EQ(shadow.position().update.estimate.h, pregme::Vector3d{});
  shadow.position_sample(zero, 30000, 6);
  ASSERT_TRUE(shadow.position().update.integrated);
  EXPECT_GT(shadow.position().update.estimate.h[0], 0.0);
  EXPECT_LT(shadow.position().update.estimate.h[1], 0.0);
  EXPECT_NEAR(shadow.position().update.estimate.h[2], 0.0, 1e-12);
}

TEST(ShadowObserver, FutureCommandsAndDuplicatesCannotExtendEstimateValidity)
{
  ShadowObserver shadow(config());
  shadow.record_torque(zero, 1000, 1);
  shadow.attitude_sample(zero, 1000, 100);
  shadow.record_torque(zero, 1000, 100000000);
  shadow.attitude_sample(zero, 1000, 100000001);
  shadow.record_torque(zero, 30000, 120000000);
  shadow.expire(150000001);
  ASSERT_TRUE(shadow.attitude().update.valid);
  shadow.expire(150000002);
  EXPECT_FALSE(shadow.attitude().update.valid);
  EXPECT_EQ(shadow.fault_count(), 1U);
  shadow.attitude_sample(zero, 20000, 150000003);
  EXPECT_FALSE(shadow.attitude().update.valid);
  shadow.attitude_sample(zero, 30000, 150000004);
  EXPECT_EQ(shadow.attitude().update.status, EsoStatus::Initialized);
  EXPECT_EQ(shadow.update_count(), 0U);
}

TEST(ShadowObserver, ReinitializesWithoutIntegratingAcrossUnpolledOutage)
{
  ShadowObserver shadow(config());
  shadow.record_torque(zero, 1000, 1);
  shadow.attitude_sample(zero, 1000, 2);
  shadow.record_torque(zero, 6000, 200000001);
  shadow.attitude_sample(zero, 6000, 200000002);
  EXPECT_EQ(shadow.attitude().update.status, EsoStatus::Initialized);
  EXPECT_EQ(shadow.fault_count(), 1U);
  EXPECT_EQ(shadow.update_count(), 0U);
  shadow.expire(200000000);
  EXPECT_FALSE(shadow.attitude().update.valid);
}

TEST(ShadowObserver, RejectsInvalidCommandsAndResetsTimeEpoch)
{
  ShadowObserver shadow(config());
  shadow.record_torque(zero, 1000, 1);
  shadow.attitude_sample(zero, 1000, 2);
  shadow.record_torque(zero, 900, 3);
  EXPECT_EQ(shadow.attitude().update.status, EsoStatus::TimestampRegression);
  shadow.record_torque(zero, 2000, 4);
  shadow.attitude_sample(zero, 2000, 5);
  ASSERT_TRUE(shadow.attitude().update.valid);
  shadow.record_torque({0.F, NAN, 0.F}, 3000, 6);
  EXPECT_EQ(shadow.attitude().update.status, EsoStatus::NonfiniteInput);
  shadow.attitude_sample(zero, 3000, 7);
  EXPECT_FALSE(shadow.attitude().update.valid);
  shadow.attitude_sample(zero, 0, 8);
  EXPECT_EQ(shadow.attitude().update.status, EsoStatus::InvalidZeroTimestamp);
  shadow.reset();
  shadow.record_torque(zero, 100, 9);
  shadow.attitude_sample(zero, 100, 10);
  EXPECT_EQ(shadow.attitude().update.status, EsoStatus::Initialized);
}

TEST(ShadowObserver, UpdateBudget)
{
  ShadowObserver shadow(config());
  constexpr int steps = 50000;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 1; i <= steps; ++i) {
    const auto stamp = static_cast<std::uint64_t>(i) * 10000;
    const auto received = static_cast<std::int64_t>(stamp) * 1000;
    shadow.record_attitude(level, stamp, received);
    shadow.record_thrust(hover, stamp, received);
    shadow.record_torque(zero, stamp, received);
    shadow.position_sample(zero, stamp, received);
    shadow.attitude_sample(zero, stamp, received);
  }
  const double elapsed_us = std::chrono::duration<double, std::micro>(
    std::chrono::steady_clock::now() - start).count();
  ASSERT_EQ(shadow.update_count(), 2U * (steps - 1U));
  std::cout << "mean_us_per_shadow_update=" << elapsed_us / (2 * steps) << "\n";
  EXPECT_LT(elapsed_us / (2 * steps), 50.0);
}

}  // namespace
