#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "pregme_core/direct_control.hpp"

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

// 仅用于离线算例。尺度是测试输入，不对应任何机体标定。
pregme::DirectControlConfig test_config()
{
  return {
    {7.72, identity, 20.0, 10.0},
    {{3.0, 3.0, 3.0}, {3.0, 3.0, 3.0}},
    {{14.0, 14.0, 10.0}, {12.0, 12.0, 10.0}}};
}

pregme::DirectControlSample hover()
{
  pregme::DirectControlSample sample{};
  sample.rotation_ned_from_frd = identity;
  sample.desired_rotation_ned_from_frd = identity;
  return sample;
}

TEST(DirectControl, PositionV1)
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
    auto sample = hover();
    const auto p = read_values<3>(fields);
    const auto v = read_values<3>(fields);
    const auto pd = read_values<3>(fields);
    const auto vd = read_values<3>(fields);
    sample.desired_acceleration_ned_m_s2 = read_values<3>(fields);
    sample.position_preset = {read_values<3>(fields), read_values<3>(fields), read_values<3>(fields)};
    sample.disturbance_ned_m_s2 = read_values<3>(fields);
    read_values<9>(fields);
    const auto expected_sliding = read_values<3>(fields);
    const auto expected_force = read_values<3>(fields);
    for (std::size_t i = 0; i < 3; ++i) {
      sample.position_error_ned_m[i] = p[i] - pd[i];
      sample.velocity_error_ned_m_s[i] = v[i] - vd[i];
    }
    const auto result = pregme::evaluate_direct_control(test_config(), sample);
    ASSERT_TRUE(result);
    for (std::size_t i = 0; i < 3; ++i) {
      EXPECT_NEAR(result->position_sliding[i], expected_sliding[i], 1e-12);
      EXPECT_NEAR(result->t_ned_n[i], expected_force[i], 1e-11);
      EXPECT_NEAR(result->force_frd_n[i], -expected_force[i], 1e-11);
    }
    ++cases;
  }
  EXPECT_EQ(cases, 3U);
}

TEST(DirectControl, AttitudeV2)
{
  std::ifstream fixture(PREGME_CONTROL_FIXTURES "/attitude_control_v2.csv");
  ASSERT_TRUE(fixture);
  std::string row;
  std::getline(fixture, row);
  unsigned cases = 0;
  while (std::getline(fixture, row)) {
    std::istringstream fields(row);
    std::string name;
    std::getline(fields, name, ',');
    SCOPED_TRACE(name);
    auto config = test_config();
    auto sample = hover();
    sample.rotation_ned_from_frd = read_values<9>(fields);
    sample.desired_rotation_ned_from_frd = read_values<9>(fields);
    config.calibration.inertia_frd_kg_m2 = read_values<9>(fields);
    sample.omega_frd_rad_s = read_values<3>(fields);
    sample.desired_omega_rad_s = read_values<3>(fields);
    sample.desired_omega_dot_rad_s2 = read_values<3>(fields);
    sample.attitude_preset = {read_values<3>(fields), read_values<3>(fields), read_values<3>(fields)};
    sample.disturbance_frd_rad_s2 = read_values<3>(fields);
    const auto expected_q_dot = read_values<3>(fields);
    const auto expected_torque = read_values<3>(fields);
    const auto result = pregme::evaluate_direct_control(config, sample);
    ASSERT_TRUE(result);
    for (std::size_t i = 0; i < 3; ++i) {
      EXPECT_NEAR(result->quaternion_vector_dot[i], expected_q_dot[i], 1e-12);
      EXPECT_NEAR(result->torque_frd_nm[i], expected_torque[i], 1e-11);
    }
    ++cases;
  }
  EXPECT_EQ(cases, 3U);
}

TEST(DirectControl, RelativeQuaternionKinematicsWithMovingReference)
{
  const auto actual = rotation({1.0, 2.0, -1.0}, 0.4);
  const auto desired = rotation({0.0, 0.0, 1.0}, 0.2);
  const Eigen::Vector3d w(0.3, -0.2, 0.15);
  const Eigen::Vector3d wd(0.04, -0.03, 0.08);
  auto sample = hover();
  sample.rotation_ned_from_frd = flatten(actual);
  sample.desired_rotation_ned_from_frd = flatten(desired);
  sample.omega_frd_rad_s = {w.x(), w.y(), w.z()};
  sample.desired_omega_rad_s = {wd.x(), wd.y(), wd.z()};
  const auto result = pregme::evaluate_direct_control(test_config(), sample);
  ASSERT_TRUE(result);
  const auto qv = [&](double t) -> Eigen::Vector3d {
      const Matrix3d r = actual * rotation(w, w.norm() * t);
      const Matrix3d rd = desired * rotation(wd, wd.norm() * t);
      return Eigen::Quaterniond(rd.transpose() * r).vec();
    };
  constexpr double dt = 1e-5;
  const Eigen::Vector3d finite_difference = (qv(dt) - qv(-dt)) / (2 * dt);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(result->quaternion_vector_dot[i], finite_difference[i], 1e-10);
  }
}

TEST(DirectControl, TrackedRollCanCrossInvertedAttitude)
{
  // 仅使用报告的角度区间构造等速参考，未回放实飞时序。测试惯量为单位阵。
  const auto config = test_config();
  const double deg = std::acos(-1.0) / 180.0;
  const double weight = config.calibration.mass_kg * 9.80665;
  auto sample = hover();
  sample.omega_frd_rad_s = {deg, 0.0, 0.0};
  sample.desired_omega_rad_s = sample.omega_frd_rad_s;
  for (int i = -23972; i <= 6174; ++i) {
    const double roll = i * deg / 100.0;
    sample.rotation_ned_from_frd = flatten(rotation({1.0, 0.0, 0.0}, roll));
    sample.desired_rotation_ned_from_frd = sample.rotation_ned_from_frd;
    const auto result = pregme::evaluate_direct_control(config, sample);
    ASSERT_TRUE(result) << i;
    EXPECT_NEAR(result->force_frd_n[0], 0.0, 1e-12);
    EXPECT_NEAR(result->force_frd_n[1], -weight * std::sin(roll), 1e-12);
    EXPECT_NEAR(result->force_frd_n[2], -weight * std::cos(roll), 1e-12);
    for (double torque : result->torque_frd_nm) {
      EXPECT_NEAR(torque, 0.0, 1e-12);
    }
  }
}

TEST(DirectControl, InvertedAttitudeWithLevelReferenceRejectsHalfTurnError)
{
  auto sample = hover();
  sample.rotation_ned_from_frd = flatten(rotation({1.0, 0.0, 0.0}, std::acos(-1.0)));
  EXPECT_FALSE(pregme::evaluate_direct_control(test_config(), sample));
}

TEST(DirectControl, IndependentReferenceAndLateralForceRoundTrip)
{
  const auto config = test_config();
  auto sample = hover();
  sample.desired_acceleration_ned_m_s2 = {1.0, 2.0, 0.0};
  sample.rotation_ned_from_frd = {0, -1, 0, 1, 0, 0, 0, 0, 1};
  sample.desired_rotation_ned_from_frd = sample.rotation_ned_from_frd;
  const auto a = pregme::evaluate_direct_control(config, sample);
  ASSERT_TRUE(a);
  EXPECT_NEAR(a->force_frd_n[0], 2.0 * 7.72, 1e-12);
  EXPECT_NEAR(a->force_frd_n[1], -7.72, 1e-12);
  EXPECT_NEAR(a->force_frd_n[2], -9.80665 * 7.72, 1e-12);
  EXPECT_EQ(a->torque_frd_nm, Vector3d{});
  sample.desired_rotation_ned_from_frd = identity;
  const auto b = pregme::evaluate_direct_control(config, sample);
  ASSERT_TRUE(b);
  EXPECT_EQ(a->force_frd_n, b->force_frd_n);
  EXPECT_NE(a->torque_frd_nm, b->torque_frd_nm);
  EXPECT_TRUE(b->outside_unit_range[5]);
  EXPECT_GT(std::abs(b->normalized_unclipped[5]), 1.0);
  std::array<float, 3> thrust{};
  std::copy_n(b->normalized_unclipped.begin(), 3, thrust.begin());
  const auto known = pregme::position_known_input(
    config.calibration, {0.70710678F, 0.F, 0.F, 0.70710678F}, thrust);
  ASSERT_TRUE(known);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR((*known)[i], sample.desired_acceleration_ned_m_s2[i], 1e-6);
  }
}

TEST(DirectControl, FullInertiaAndGyroscopicRoundTrip)
{
  auto config = test_config();
  config.calibration.inertia_frd_kg_m2 = {2, 0.5, 0, 0.5, 2, 0.25, 0, 0.25, 3};
  auto sample = hover();
  sample.desired_omega_dot_rad_s2 = {1.0, 0.0, 0.0};
  const auto stationary = pregme::evaluate_direct_control(config, sample);
  ASSERT_TRUE(stationary);
  EXPECT_NEAR(stationary->torque_frd_nm[0], 2.0, 1e-12);
  EXPECT_NEAR(stationary->torque_frd_nm[1], 0.5, 1e-12);
  EXPECT_NEAR(stationary->normalized_unclipped[3], 0.1, 1e-12);
  EXPECT_NEAR(stationary->normalized_unclipped[4], 0.0, 1e-12);
  sample.omega_frd_rad_s = sample.desired_omega_rad_s = {0.5, -0.25, 0.75};
  const auto rotating = pregme::evaluate_direct_control(config, sample);
  ASSERT_TRUE(rotating);
  std::array<float, 3> torque{};
  std::copy_n(rotating->normalized_unclipped.begin() + 3, 3, torque.begin());
  const auto known = pregme::attitude_known_input(
    config.calibration, {0.5F, -0.25F, 0.75F}, torque);
  ASSERT_TRUE(known);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR((*known)[i], sample.desired_omega_dot_rad_s2[i], 1e-6);
  }
}

TEST(DirectControl, RejectsInvalidStateCalibrationAndSingularities)
{
  const auto config = test_config();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const double invalid : {nan, 0.0, -1.0}) {
    auto bad = config;
    bad.calibration.inertia_frd_kg_m2[0] = invalid;
    EXPECT_FALSE(pregme::evaluate_direct_control(bad, hover()));
    bad = config;
    bad.position.lambda[1] = invalid;
    EXPECT_FALSE(pregme::evaluate_direct_control(bad, hover()));
    bad = config;
    bad.attitude.gain[2] = invalid;
    EXPECT_FALSE(pregme::evaluate_direct_control(bad, hover()));
    bad = config;
    bad.calibration.accel_scale_m_s2 = invalid;
    EXPECT_FALSE(pregme::evaluate_direct_control(bad, hover()));
  }
  auto bad = config;
  bad.calibration.inertia_frd_kg_m2[1] = 0.25;
  EXPECT_FALSE(pregme::evaluate_direct_control(bad, hover()));
  auto sample = hover();
  sample.rotation_ned_from_frd[0] = -1.0;
  EXPECT_FALSE(pregme::evaluate_direct_control(config, sample));
  sample.rotation_ned_from_frd[4] = -1.0;
  EXPECT_FALSE(pregme::evaluate_direct_control(config, sample));
  sample = hover();
  sample.desired_rotation_ned_from_frd[1] = 0.01;
  EXPECT_FALSE(pregme::evaluate_direct_control(config, sample));
  sample = hover();
  sample.disturbance_ned_m_s2[0] = nan;
  EXPECT_FALSE(pregme::evaluate_direct_control(config, sample));
  sample = hover();
  sample.desired_omega_dot_rad_s2[2] = nan;
  EXPECT_FALSE(pregme::evaluate_direct_control(config, sample));
  sample = hover();
  sample.position_error_ned_m[0] = std::numeric_limits<double>::max();
  EXPECT_FALSE(pregme::evaluate_direct_control(config, sample));
}

TEST(DirectControl, BoundedSixAxisCorrectionAndInvalidStep)
{
  const auto calibration = test_config().calibration;
  const Matrix3dRowMajor r{0, -1, 0, 1, 0, 0, 0, 0, 1};
  pregme::CorrectionLimits limits{};
  limits.magnitude.fill(0.08);
  limits.slew_per_s.fill(1.0);
  limits.minimum_dt_s = 0.005;
  limits.maximum_dt_s = 0.02;
  pregme::SixAxes previous{};
  const auto evaluate = [&](double fraction, double dt) {
      return pregme::bounded_disturbance_delta(
        calibration, r, {4, -4, 4}, {2, -2, 2}, limits, previous, fraction, dt);
    };
  const auto first = evaluate(0.5, 0.01);
  ASSERT_TRUE(first);
  const pregme::SixAxes signs{1, 1, -1, -1, 1, -1};
  for (std::size_t i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(first->requested[i], signs[i] * 0.1);
    EXPECT_DOUBLE_EQ(first->limited[i], signs[i] * 0.01);
    EXPECT_TRUE(first->amplitude_limited[i]);
    EXPECT_TRUE(first->slew_limited[i]);
  }
  previous = first->limited;
  const auto fade = evaluate(0.0, 0.005);
  ASSERT_TRUE(fade);
  EXPECT_DOUBLE_EQ(fade->limited[0], 0.005);
  EXPECT_FALSE(evaluate(-0.01, 0.01));
  EXPECT_FALSE(evaluate(1.01, 0.01));
  EXPECT_FALSE(evaluate(0.5, 0.0));
  EXPECT_FALSE(evaluate(0.5, 0.03));
  previous[4] = 0.09;
  EXPECT_FALSE(evaluate(0.5, 0.01));
  previous = {};
  limits.slew_per_s[2] = 0.0;
  EXPECT_FALSE(evaluate(0.5, 0.01));
}

}  // namespace
