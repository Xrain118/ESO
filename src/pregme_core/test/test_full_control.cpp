#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "pregme_core/full_control.hpp"

namespace
{

using pregme::Matrix3dRowMajor;
using pregme::Vector3d;
using Eigen::Matrix3d;

constexpr Matrix3dRowMajor identity{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};

template<std::size_t N>
std::array<double, N> read_values(std::istream & line)
{
  std::array<double, N> values{};
  for (double & value : values) {
    std::string field;
    std::getline(line, field, ',');
    value = std::stod(field);
  }
  return values;
}

Matrix3dRowMajor flatten(const Matrix3d & rotation)
{
  Matrix3dRowMajor values;
  Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(values.data()) = rotation;
  return values;
}

Matrix3d rotation(const Eigen::Vector3d & axis, double angle)
{
  return Eigen::AngleAxisd(angle, axis.normalized()).toRotationMatrix();
}

pregme::FullControlConfig test_config()
{
  pregme::FullControlConfig cfg{};
  cfg.mass_kg = 2.0;
  cfg.inertia_frd_kg_m2 = identity;
  cfg.position = {
    {{3.0, 3.0, 3.0}, {0.05, 0.05, 0.05}, {1.0, 1.0, 1.0}},
    {5.0, 5.0, 5.0}, {3.0, 3.0, 3.0}, {3.0, 3.0, 3.0},
    {{0.1, 0.1, 0.1}, {0.5, 0.5, 0.5}, 0.5, 5.0, 0.001, 0.15}};
  cfg.attitude = cfg.position;
  cfg.thrust_n_per_unit = 30.0;
  cfg.torque_nm_per_unit = {4.0, 3.0, 1.0};
  cfg.thrust_limit = 0.9;
  cfg.torque_limit = {0.2, 0.2, 0.1};
  cfg.thrust_rate_per_s = 2.0;
  cfg.torque_rate_per_s = {1.0, 1.0, 1.0};
  return cfg;
}

bool ground_step(pregme::FullController & controller, const pregme::FullControlSample & sample,
  pregme::FullControlResult & result)
{
  controller.record_attitude(sample.state.attitude_wxyz, sample.state.local_position_timestamp_sample_us);
  return controller.step(sample, result);
}

TEST(FullControl, PositionV1)
{
  std::ifstream fixture(PREGME_CONTROL_FIXTURES "/position_control_v1.csv");
  ASSERT_TRUE(fixture);
  std::string row;
  std::getline(fixture, row);
  unsigned cases = 0;
  while (std::getline(fixture, row)) {
    std::istringstream fields(row);
    std::string name;
    std::getline(fields, name, ',');
    SCOPED_TRACE(name);
    const auto p = read_values<3>(fields);
    const auto v = read_values<3>(fields);
    const auto pd = read_values<3>(fields);
    const auto vd = read_values<3>(fields);
    const auto ad = read_values<3>(fields);
    const auto beta = read_values<3>(fields);
    const auto beta_dot = read_values<3>(fields);
    const auto beta_ddot = read_values<3>(fields);
    const auto disturbance = read_values<3>(fields);
    read_values<9>(fields);
    const auto expected_sliding = read_values<3>(fields);
    const auto expected_force = read_values<3>(fields);
    Vector3d error{}, error_dot{};
    for (std::size_t i = 0; i < 3; ++i) {
      error[i] = p[i] - pd[i];
      error_dot[i] = v[i] - vd[i];
    }
    const auto result = pregme::position_force(
      7.72, test_config().position, error, error_dot, beta, beta_dot, beta_ddot, ad, disturbance);
    for (std::size_t i = 0; i < 3; ++i) {
      EXPECT_NEAR(result.sliding[i], expected_sliding[i], 1e-12);
      EXPECT_NEAR(result.force_ned_n[i], expected_force[i], 1e-11);
    }
    ++cases;
  }
  EXPECT_EQ(cases, 3U);
}

TEST(FullControl, AttitudeV2)
{
  std::ifstream fixture(PREGME_CONTROL_FIXTURES "/attitude_control_v2.csv");
  ASSERT_TRUE(fixture);
  pregme::TrackingConfig config{};
  config.lambda = {14.0, 14.0, 10.0};
  config.gain = {12.0, 12.0, 10.0};
  std::string row;
  std::getline(fixture, row);
  unsigned cases = 0;
  while (std::getline(fixture, row)) {
    std::istringstream fields(row);
    std::string name;
    std::getline(fields, name, ',');
    SCOPED_TRACE(name);
    const auto r = read_values<9>(fields);
    const auto rd = read_values<9>(fields);
    const auto inertia = read_values<9>(fields);
    const auto w = read_values<3>(fields);
    const auto wd = read_values<3>(fields);
    const auto wd_dot = read_values<3>(fields);
    const auto beta = read_values<3>(fields);
    const auto beta_dot = read_values<3>(fields);
    const auto beta_ddot = read_values<3>(fields);
    const auto disturbance = read_values<3>(fields);
    const auto expected_q_dot = read_values<3>(fields);
    const auto expected_torque = read_values<3>(fields);
    pregme::AttitudeError error{};
    Vector3d torque{};
    ASSERT_TRUE(pregme::attitude_error(r, rd, w, wd, error));
    ASSERT_TRUE(pregme::attitude_torque(
      r, rd, inertia, config, w, wd, wd_dot, beta, beta_dot, beta_ddot, disturbance, torque));
    for (std::size_t i = 0; i < 3; ++i) {
      EXPECT_NEAR(error.quaternion_vector_dot[i], expected_q_dot[i], 1e-12);
      EXPECT_NEAR(torque[i], expected_torque[i], 1e-11);
    }
    ++cases;
  }
  EXPECT_EQ(cases, 3U);
}

TEST(FullControl, RelativeQuaternionKinematicsWithMovingReference)
{
  const auto actual = rotation({1.0, 2.0, -1.0}, 0.4);
  const auto desired = rotation({0.0, 0.0, 1.0}, 0.2);
  const Eigen::Vector3d w(0.3, -0.2, 0.15);
  const Eigen::Vector3d wd(0.04, -0.03, 0.08);
  pregme::AttitudeError error{};
  ASSERT_TRUE(pregme::attitude_error(
    flatten(actual), flatten(desired), {w.x(), w.y(), w.z()}, {wd.x(), wd.y(), wd.z()}, error));
  const auto qv = [&](double t) -> Eigen::Vector3d {
      const Matrix3d r = actual * rotation(w, w.norm() * t);
      const Matrix3d rd = desired * rotation(wd, wd.norm() * t);
      return Eigen::Quaterniond(rd.transpose() * r).vec();
    };
  constexpr double dt = 1e-5;
  const Eigen::Vector3d finite_difference = (qv(dt) - qv(-dt)) / (2 * dt);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(error.quaternion_vector_dot[i], finite_difference[i], 1e-10);
  }
  EXPECT_FALSE(pregme::attitude_error(
    flatten(rotation({1.0, 0.0, 0.0}, std::acos(-1.0))), identity, {}, {}, error));
}

TEST(FullControl, NormalizesSignsAndBoundsTheCompleteWrench)
{
  auto cfg = test_config();
  const auto hover = pregme::normalized_command(cfg, 2 * 9.80665, {0.1, -0.06, 0.01}, {}, 1.0);
  ASSERT_TRUE(hover.valid);
  EXPECT_EQ(hover.thrust_frd[0], 0.0F);
  EXPECT_EQ(hover.thrust_frd[1], 0.0F);
  EXPECT_NEAR(hover.thrust_frd[2], -2 * 9.80665 / 30.0, 1e-7);
  EXPECT_NEAR(hover.torque_frd[0], 0.025, 1e-8);
  EXPECT_NEAR(hover.torque_frd[1], -0.02, 1e-8);
  EXPECT_NEAR(hover.torque_frd[2], 0.01, 1e-8);
  for (double thrust : {0.02, 0.5, 0.9}) {
    const auto command = pregme::normalized_command(cfg, thrust * 30.0, {5, -5, 5}, {}, 1.0);
    ASSERT_TRUE(command.valid);
    const auto & t = command.torque_frd;
    EXPECT_LE(std::abs(t[0]) + std::abs(t[1]) + std::abs(t[2]),
      std::min(thrust, 1.0 - thrust) + 1e-7);
  }
  const auto ramp = pregme::normalized_command(cfg, 40, {5, 5, 5}, {}, 0.01);
  EXPECT_NEAR(ramp.thrust_frd[2], -0.02, 1e-8);
  cfg.torque_nm_per_unit[2] = 0.0;
  EXPECT_FALSE(pregme::normalized_command(cfg, 10, {}, {}, 1.0).valid);
}

TEST(FullControl, ReportsPhysicalAxisHeadroomAndSlewLimitsSeparately)
{
  auto cfg = test_config();
  pregme::ControlLimits limits;
  for (unsigned axis = 0; axis < 4; ++axis) {
    Vector3d torque{};
    double thrust = 15.0;
    if (axis == 3) {
      thrust = 30.0;
    } else {
      torque[axis] = -2.0 * cfg.torque_limit[axis] * cfg.torque_nm_per_unit[axis];
    }
    ASSERT_TRUE(pregme::normalized_command(cfg, thrust, torque, {}, 1., &limits).valid);
    EXPECT_EQ(limits.flags, 1U << axis);
    EXPECT_DOUBLE_EQ(limits.raw[axis], axis == 3 ? 1.0 : -2.0 * cfg.torque_limit[axis]);
  }
  ASSERT_TRUE(pregme::normalized_command(cfg, 24., {0.6, 0.45, 0.08}, {}, 1., &limits).valid);
  EXPECT_EQ(limits.flags, pregme::LimitHeadroom);
  ASSERT_TRUE(pregme::normalized_command(cfg, 15., {}, {}, .001, &limits).valid);
  EXPECT_EQ(limits.flags, pregme::LimitSlew);
  cfg.clip_duration_ms = 0;
  EXPECT_FALSE(pregme::is_valid(cfg));
}

TEST(FullControl, ClippingTimersRequireContinuousFreshSamplesOfTheSameCondition)
{
  pregme::ClippingMonitor monitor;
  constexpr std::uint64_t threshold = 500000;
  for (unsigned i = 0; i < 5; ++i) {
    const auto flag = 1U << i;
    monitor = {};
    EXPECT_EQ(monitor.update(1000, flag, threshold), 0U);
    EXPECT_EQ(monitor.update(500999, flag, threshold), 0U);
    EXPECT_EQ(monitor.update(500999, 0, threshold), 0U);  // duplicate cannot clear
    EXPECT_EQ(monitor.update(501000, flag, threshold), flag);
    EXPECT_EQ(monitor.update(501001, 0, threshold), 0U);
    EXPECT_EQ(monitor.update(501002, flag, threshold), 0U);
  }
  monitor = {};
  EXPECT_EQ(monitor.update(1000, pregme::LimitRoll, threshold), 0U);
  EXPECT_EQ(monitor.update(400000, pregme::LimitPitch, threshold), 0U);
  EXPECT_EQ(monitor.update(550000, pregme::LimitRoll, threshold), 0U);
  EXPECT_EQ(monitor.update(900000, pregme::LimitSlew, threshold), 0U);
  EXPECT_EQ(monitor.update(2000000, pregme::LimitSlew, threshold), 0U);
}

TEST(FullControl, ResetStartsANewClippingWindow)
{
  auto cfg = test_config();
  cfg.clip_duration_ms = 20;
  pregme::FullController controller(cfg);
  pregme::FullControlSample sample{};
  sample.landed = true;
  sample.state.attitude_wxyz = {1, 0, 0, 0};
  pregme::FullControlResult result{};
  for (int session = 0; session < 2; ++session) {
    controller.reset();
    for (int i = 0; i < 4; ++i) {
      sample.state.angular_velocity_timestamp_sample_us += 10000;
      sample.state.local_position_timestamp_sample_us = sample.state.angular_velocity_timestamp_sample_us;
      sample.state.position_ned[2] = i == 0 ? 0.f : 1.f;
      bool ok = ground_step(controller, sample, result);
      if (i < 3) {
        ASSERT_TRUE(ok) << i << " " << result.failure_stage;
        controller.commit(result.command);
        controller.record_applied(result.command, sample.state.angular_velocity_timestamp_sample_us);
      } else {
        EXPECT_FALSE(ok);
        EXPECT_FALSE(result.command.valid);
        EXPECT_EQ(result.failure_fault, pregme::FaultSustainedControlClipping);
        EXPECT_EQ(result.limits.sustained, pregme::LimitCollective);
      }
    }
  }
}

TEST(FullControl, EquivalentQuaternionSignsAcrossYawWrapGiveIdenticalCommands)
{
  auto config = test_config();
  // This 650 ms synthetic trajectory exercises the quaternion wrap even under clipping.
  config.clip_duration_ms = 1000;
  config.yaw_change_rad = 0.2;
  pregme::FullControlSample sample{};
  // Start near +pi and track an increasing yaw through the wrap.
  sample.landed = true;
  const double origin = 3.13;
  config.takeoff_time_s = 0.05;
  config.hover_time_s = 0.0;
  config.maneuver_time_s = 0.5;
  config.takeoff_height_m = 0.00001;
  config.translation_ned_m = {};
  pregme::FullController continuous(config), flipped(config);
  for (unsigned i = 0; i < 65; ++i) {
    double t = std::clamp((0.01 * i - 0.05) / 0.5, 0., 1.);
    const double yaw = origin + 0.2 * t*t*t * (10.0 + t * (-15.0 + 6.0*t));
    sample.state.attitude_wxyz = {static_cast<float>(std::cos(0.5*yaw)), 0, 0,
      static_cast<float>(std::sin(0.5*yaw))};
    sample.state.angular_velocity_timestamp_sample_us = 1000 + i * 10000;
    sample.state.local_position_timestamp_sample_us = sample.state.angular_velocity_timestamp_sample_us;
    pregme::FullControlResult a{}, b{};
    ASSERT_TRUE(ground_step(continuous, sample, a)) << i << " " << a.failure_stage;
    if (i % 2) {
      for (auto & value : sample.state.attitude_wxyz) {value = -value;}
    }
    ASSERT_TRUE(ground_step(flipped, sample, b)) << i << " " << b.failure_stage;
    EXPECT_EQ(a.limits.flags, b.limits.flags);
    EXPECT_EQ(a.command.thrust_frd, b.command.thrust_frd);
    EXPECT_EQ(a.command.torque_frd, b.command.torque_frd);
    continuous.commit(a.command);
    continuous.record_applied(a.command, sample.state.angular_velocity_timestamp_sample_us);
    flipped.commit(b.command);
    flipped.record_applied(b.command, sample.state.angular_velocity_timestamp_sample_us);
  }
}

TEST(FullControl, IdentifiesAttitudeEnvelopeBeforeTorqueSolve)
{
  auto cfg = test_config();
  cfg.attitude.envelope.rho_0 = {0.2, 0.2, 0.2};
  pregme::FullController controller(cfg);
  pregme::FullControlSample sample{};
  sample.landed = true;
  sample.state.attitude_wxyz = {1, 0, 0, 0};
  sample.state.angular_velocity_timestamp_sample_us = 10000;
  sample.state.local_position_timestamp_sample_us = 10000;
  pregme::FullControlResult result{};
  ASSERT_TRUE(ground_step(controller, sample, result));
  controller.commit(result.command);
  controller.record_applied(result.command, sample.state.angular_velocity_timestamp_sample_us);
  sample.state.attitude_wxyz = {0.8660254f, 0.5f, 0, 0};
  sample.state.angular_velocity_timestamp_sample_us += 10000;
  sample.state.local_position_timestamp_sample_us += 10000;
  EXPECT_FALSE(ground_step(controller, sample, result));
  EXPECT_STREQ(result.failure_stage, "attitude envelope");
  EXPECT_EQ(result.failure_fault, pregme::FaultControlComputation | pregme::FaultAttitudeEnvelope);
}

TEST(FullControl, RejectsSingularRelativeAttitudeExpiredDerivativeAndEnvelopeBreach)
{
  pregme::AttitudeError error{};
  EXPECT_FALSE(pregme::attitude_error(
    flatten(rotation(Eigen::Vector3d::UnitX(), std::acos(-1.0))), identity, {}, {}, error));
  pregme::FullControlSample sample{};
  sample.landed = true;
  sample.state.attitude_wxyz = {1, 0, 0, 0};
  sample.state.angular_velocity_timestamp_sample_us = 10000;
  sample.state.local_position_timestamp_sample_us = 10000;
  pregme::FullController controller(test_config());
  pregme::FullControlResult result{};
  ASSERT_TRUE(ground_step(controller, sample, result));
  controller.commit(result.command);
  controller.record_applied(result.command, sample.state.angular_velocity_timestamp_sample_us);
  sample.state.angular_velocity_timestamp_sample_us += 200000;
  EXPECT_FALSE(ground_step(controller, sample, result));
  EXPECT_FALSE(result.command.valid);
  EXPECT_STREQ(result.failure_stage, "sample time or calibration");
  controller.reset();
  sample.state.local_position_timestamp_sample_us = sample.state.angular_velocity_timestamp_sample_us;
  ASSERT_TRUE(ground_step(controller, sample, result));
  sample.state.angular_velocity_timestamp_sample_us += 10000;
  sample.state.local_position_timestamp_sample_us += 10000;
  sample.state.position_ned[0] = 3.f;
  EXPECT_FALSE(ground_step(controller, sample, result));
  EXPECT_FALSE(result.command.valid);
  EXPECT_STREQ(result.failure_stage, "position envelope");
}
TEST(FullControlTiming, Selects96msNot104msAndDoesNotReintegratePosition)
{
  auto cfg = test_config();
  pregme::FullController controller(cfg);
  pregme::FullControlSample sample{};
  sample.landed = true;
  sample.state.attitude_wxyz = {1, 0, 0, 0};
  sample.state.local_position_timestamp_sample_us = 100000;
  sample.state.angular_velocity_timestamp_sample_us = 104000;
  controller.record_attitude({1, 0, 0, 0}, 96000);
  controller.record_attitude({0.99995f, 0.01f, 0, 0}, 104000);
  pregme::ControlOutput applied{};
  controller.record_applied(applied, 90000);
  pregme::FullControlResult result{};
  ASSERT_TRUE(controller.step(sample, result)) << result.failure_stage;
  EXPECT_EQ(result.position_pairing.orientation_us, 96000U);
  sample.landed = false;
  sample.state.local_position_timestamp_sample_us = 110000;
  sample.state.angular_velocity_timestamp_sample_us = 114000;
  ASSERT_TRUE(controller.step(sample, result)) << result.failure_stage;
  sample.state.angular_velocity_timestamp_sample_us = 124000;
  ASSERT_TRUE(controller.step(sample, result)) << result.failure_stage;
  EXPECT_FALSE(result.position_pairing.estimate.integrated);
  EXPECT_TRUE(result.attitude_pairing.estimate.integrated);
  sample.state.local_position_timestamp_sample_us = 120000;
  sample.state.angular_velocity_timestamp_sample_us = 134000;
  ASSERT_TRUE(controller.step(sample, result)) << result.failure_stage;
  EXPECT_TRUE(result.position_pairing.estimate.integrated);
  EXPECT_DOUBLE_EQ(result.position_pairing.dt_s, 0.01);
  sample.state.angular_velocity_timestamp_sample_us = 194000;
  EXPECT_FALSE(controller.step(sample, result));
  EXPECT_FALSE(result.position_pairing.estimate.valid);
  EXPECT_TRUE(result.failure_fault & pregme::FaultObserverTiming);
}

TEST(FullControlTiming, FutureOnlyOrientationCannotStartControl)
{
  pregme::FullController controller(test_config());
  pregme::FullControlSample sample{};
  sample.landed = true;
  sample.state.attitude_wxyz = {1, 0, 0, 0};
  sample.state.local_position_timestamp_sample_us = 100000;
  sample.state.angular_velocity_timestamp_sample_us = 104000;
  controller.record_attitude(sample.state.attitude_wxyz, 104000);
  pregme::FullControlResult result{};
  EXPECT_FALSE(controller.step(sample, result));
  EXPECT_FALSE(result.command.valid);
  EXPECT_TRUE(result.failure_fault & pregme::FaultObserverTiming);
}

TEST(FullControlTiming, QueuesPositionNewerThanTheControlSample)
{
  pregme::FullController controller(test_config());
  pregme::FullControlSample sample{};
  sample.landed = true;
  sample.state.attitude_wxyz = {1, 0, 0, 0};
  sample.state.attitude_timestamp_sample_us = 104000;
  sample.state.local_position_timestamp_sample_us = 104000;
  sample.state.angular_velocity_timestamp_sample_us = 100000;
  controller.record_position({}, {}, 96000);
  controller.record_attitude({1, 0, 0, 0}, 96000);
  controller.record_applied({}, 90000);
  pregme::FullControlResult result{};
  ASSERT_TRUE(controller.step(sample, result)) << result.failure_stage;
  EXPECT_EQ(result.position_pairing.measurement_us, 96000U);
  EXPECT_EQ(result.position_pairing.orientation_us, 96000U);
  sample.state.angular_velocity_timestamp_sample_us = 108000;
  ASSERT_TRUE(controller.step(sample, result)) << result.failure_stage;
  EXPECT_EQ(result.position_pairing.measurement_us, 104000U);
  EXPECT_EQ(result.position_pairing.orientation_us, 104000U);
}

TEST(FullControlTiming, HistoryRejectsDuplicatesRegressionAndExpiredSamples)
{
  pregme::SampleHistory<int, 2> history;
  EXPECT_TRUE(history.record(1, 96000, 1));
  EXPECT_TRUE(history.record(2, 104000, 2));
  EXPECT_FALSE(history.record(3, 96000, 3));
  EXPECT_FALSE(history.record(3, 104000, 3));
  ASSERT_NE(history.aligned(100000, 6000), nullptr);
  EXPECT_EQ(history.aligned(100000, 6000)->value, 1);
  EXPECT_EQ(history.aligned(100000, 3000), nullptr);
  EXPECT_EQ(history.aligned(100000, 100, 6000, 10), nullptr);
  EXPECT_EQ(history.aligned(100000, 0, 6000, 10), nullptr);
  EXPECT_TRUE(history.record(3, 110000, 3));
  EXPECT_EQ(history.aligned(100000, 6000), nullptr);
}

TEST(FullControlTiming, EffectiveInputChangesOnlyAtItsRecordedTime)
{
  const auto cfg = test_config().position.eso;
  pregme::VariableGainEso eso(cfg);
  ASSERT_TRUE(eso.update({}, {}, 100000).valid);
  const pregme::EsoInputSegment segments[] = {{105000, {0, 0, 0}}, {110000, {0, 0, 2}}};
  const auto actual = eso.update_interval({}, 110000, segments, 2);
  ASSERT_TRUE(actual.valid);
  pregme::Vector3d expected{};
  ASSERT_TRUE(pregme::variable_gain_eso_rk4_step(cfg, {}, {}, {}, .005, expected));
  ASSERT_TRUE(pregme::variable_gain_eso_rk4_step(cfg, expected, {}, {0, 0, 2}, .005, expected));
  EXPECT_EQ(actual.estimate.h, expected);
  const auto duplicate = eso.update_interval({NAN, NAN, NAN}, 110000, nullptr, 0);
  EXPECT_TRUE(duplicate.valid);
  EXPECT_FALSE(duplicate.integrated);
  EXPECT_EQ(duplicate.estimate.h, expected);
  const pregme::EsoInputSegment incomplete[] = {{115000, {0, 0, 2}}};
  EXPECT_FALSE(eso.update_interval({}, 120000, incomplete, 1).valid);
}

}  // namespace

TEST(HoverHandover, WarmObserversSeedSlewAndHoldReference)
{
  auto cfg = test_config();
  pregme::FullController controller(cfg);
  pregme::FullControlResult observed{}, result{};
  pregme::ControlOutput native{{0.f, 0.f, -.6f}, {.01f, -.01f, .001f}, true};
  pregme::PositionReference ref{};
  ref.position_ned_m = {1., 2., -1.};
  ref.yaw_ned_rad = .3;
  EXPECT_FALSE(controller.initialize_hover(ref, native, 990000, 1000000));
  pregme::InputState state{};
  state.position_ned = {1.f, 2.f, -1.f};
  state.attitude_wxyz = {1.f,0.f,0.f,0.f};
  for (std::uint64_t t = 1000000; t <= 1100000; t += 10000) {
    state.local_position_timestamp_sample_us = t;
    state.attitude_timestamp_sample_us = t;
    state.angular_velocity_timestamp_sample_us = t;
    controller.record_applied(native, t);
    ASSERT_TRUE(controller.observe(state, observed));
  }
  const auto innovation = observed.position_pairing.estimate.estimate.innovation;
  EXPECT_FALSE(controller.initialize_hover(ref, native, 1000000, 1110000));
  auto bad = ref; bad.velocity_ned_m_s[0] = .1;
  EXPECT_FALSE(controller.initialize_hover(bad, native, 1100000, 1110000));
  auto saturated = native;
  saturated.thrust_frd[2] = -.89f;
  saturated.torque_frd = {.1f, .1f, .05f};
  EXPECT_FALSE(controller.initialize_hover(ref, saturated, 1100000, 1110000));
  EXPECT_FALSE(controller.initialize_hover(ref, native, 1110000, 1110000));
  ASSERT_TRUE(controller.initialize_hover(ref, native, 1100000, 1110000));
  ASSERT_TRUE(controller.step({state, false, 1110000}, result));
  EXPECT_EQ(result.position_pairing.estimate.estimate.innovation, innovation);
  EXPECT_FALSE(result.position_pairing.estimate.integrated);
  EXPECT_EQ(result.reference.position_ned_m, ref.position_ned_m);
  EXPECT_DOUBLE_EQ(result.reference.yaw_ned_rad, .3);
  EXPECT_LE(std::abs(result.command.thrust_frd[2]-native.thrust_frd[2]), cfg.thrust_rate_per_s*.01+1e-7);
  for (unsigned i=0;i<3;++i) {
    EXPECT_LE(std::abs(result.command.torque_frd[i]-native.torque_frd[i]), cfg.torque_rate_per_s[i]*.01+1e-7);
  }
  controller.commit(result.command);
  for (std::uint64_t t=1110000;t<=1300000;t+=10000) {
    state.local_position_timestamp_sample_us = t;
    state.attitude_timestamp_sample_us = t;
    state.angular_velocity_timestamp_sample_us = t;
    controller.record_applied(result.command, t);
    ASSERT_TRUE(controller.step({state,false,t+1000},result));
    EXPECT_EQ(result.reference.position_ned_m,ref.position_ned_m);
    EXPECT_EQ(result.reference.velocity_ned_m_s, Vector3d{});
    controller.commit(result.command);
  }
  controller.reset();
  EXPECT_FALSE(controller.initialize_hover(ref,native,1300000,1301000));
}

TEST(Stage5Candidate, ReadOnlyCandidateTracksValidReferenceAndResetsWithoutAffectingMode3)
{
  auto cfg = test_config();
  pregme::FullController candidate_ctrl(cfg);
  pregme::FullController mode3_ctrl(cfg);

  pregme::ObserverPairing pos_obs{}, att_obs{};
  pos_obs.estimate.valid = true;
  pos_obs.estimate.status = pregme::EsoStatus::Integrated;
  pos_obs.estimate.estimate.disturbance_hat = {0.1, -0.05, 0.2};
  pos_obs.measurement_us = 1000000;
  pos_obs.orientation_us = 1000000;
  pos_obs.input_first_us = 990000;
  pos_obs.input_last_us = 1000000;
  pos_obs.dt_s = 0.01;
  att_obs = pos_obs;
  att_obs.estimate.estimate.disturbance_hat = {0.02, -0.03, 0.01};

  pregme::InputState state{};
  state.position_ned = {0.1f, -0.1f, 0.0f};
  state.velocity_ned = {0.0f, 0.0f, 0.0f};
  state.attitude_wxyz = {1.0f, 0.0f, 0.0f, 0.0f};
  state.angular_velocity_frd = {0.01f, -0.02f, 0.005f};
  state.local_position_timestamp_sample_us = 1000000;
  state.attitude_timestamp_sample_us = 1000000;
  state.angular_velocity_timestamp_sample_us = 1000000;

  pregme::PositionReference ref{};
  ref.position_ned_m = {0.0, 0.0, -1.0};
  ref.yaw_ned_rad = 0.15;
  ref.timestamp_us = 1000000;

  pregme::FullControlResult cand{};
  ASSERT_TRUE(candidate_ctrl.evaluate_candidate(state, ref, pos_obs, att_obs, cand));
  EXPECT_TRUE(cand.command.valid);
  EXPECT_EQ(cand.failure_fault, pregme::FaultNone);
  EXPECT_DOUBLE_EQ(cand.elapsed_s, 0.0);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_TRUE(std::isfinite(cand.force_ned_n[i]));
    EXPECT_TRUE(std::isfinite(cand.torque_frd_nm[i]));
    EXPECT_TRUE(std::isfinite(cand.position_sliding[i]));
    EXPECT_TRUE(std::isfinite(cand.attitude_sliding[i]));
    EXPECT_GT(cand.position_envelope[i], 0.0);
    EXPECT_GT(cand.attitude_envelope[i], 0.0);
    EXPECT_NEAR(
      cand.position_margin[i],
      cand.position_envelope[i] - std::abs(cand.position_error[i]), 1e-12);
    EXPECT_NEAR(
      cand.attitude_margin[i],
      cand.attitude_envelope[i] - std::abs(cand.attitude_error_qv[i]), 1e-12);
  }

  // Advance a second valid step to exercise desired attitude derivative filtering and preset evolution.
  state.local_position_timestamp_sample_us = 1010000;
  state.attitude_timestamp_sample_us = 1010000;
  state.angular_velocity_timestamp_sample_us = 1010000;
  pos_obs.measurement_us = 1010000;
  att_obs.measurement_us = 1010000;
  ref.timestamp_us = 1010000;
  ASSERT_TRUE(candidate_ctrl.evaluate_candidate(state, ref, pos_obs, att_obs, cand));
  EXPECT_NEAR(cand.elapsed_s, 0.01, 1e-12);
  EXPECT_NEAR(cand.dt_s, 0.01, 1e-12);

  // Missing / non-finite reference invalidates the candidate and resets tracking cleanly.
  auto bad_ref = ref;
  bad_ref.yaw_ned_rad = NAN;
  state.local_position_timestamp_sample_us = 1020000;
  state.attitude_timestamp_sample_us = 1020000;
  state.angular_velocity_timestamp_sample_us = 1020000;
  EXPECT_FALSE(candidate_ctrl.evaluate_candidate(state, bad_ref, pos_obs, att_obs, cand));
  EXPECT_FALSE(cand.command.valid);
  EXPECT_EQ(cand.failure_fault, pregme::FaultReference);

  // Subsequent valid reference starts a fresh candidate window (elapsed_s == 0).
  state.local_position_timestamp_sample_us = 1030000;
  state.attitude_timestamp_sample_us = 1030000;
  state.angular_velocity_timestamp_sample_us = 1030000;
  ref.timestamp_us = 1030000;
  ASSERT_TRUE(candidate_ctrl.evaluate_candidate(state, ref, pos_obs, att_obs, cand));
  EXPECT_DOUBLE_EQ(cand.elapsed_s, 0.0);

  // Separate Mode 3 controller instance remains completely untouched.
  pregme::FullControlSample m3_sample{state, true, 1031000};
  pregme::FullControlResult m3_res{};
  mode3_ctrl.record_attitude(state.attitude_wxyz, state.attitude_timestamp_sample_us);
  ASSERT_TRUE(mode3_ctrl.step(m3_sample, m3_res));
  EXPECT_DOUBLE_EQ(m3_res.elapsed_s, 0.0);
}
