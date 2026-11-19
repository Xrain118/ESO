#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "pregme_core/envelope.hpp"
#include "pregme_core/preset_trajectory.hpp"

namespace
{

pregme::EnvelopeParameters envelope_parameters()
{
  return pregme::EnvelopeParameters{
    {3.0, 2.0, 1.0}, {0.05, 0.06, 0.07}, {1.0, 1.5, 0.5}};
}

pregme::PresetTrajectoryParameters trajectory_parameters()
{
  return pregme::PresetTrajectoryParameters{
    {0.4, -0.2, 0.1}, {0.05, 0.1, -0.03}, {1.0, 1.5, 0.5}, {5.0, 4.0, 3.0}};
}

double relative_error(const double actual, const double expected)
{
  return std::abs(actual - expected) / std::max(1.0, std::abs(expected));
}

}  // namespace

TEST(Envelope, InitialAsymptoticAndInitialDerivative)
{
  const auto parameters = envelope_parameters();
  pregme::Vector3d initial{};
  pregme::Vector3d asymptotic{};
  pregme::Vector3d initial_dot{};
  ASSERT_TRUE(pregme::envelope(parameters, 0.0, initial));
  ASSERT_TRUE(pregme::envelope(parameters, 1.0e6, asymptotic));
  ASSERT_TRUE(pregme::envelope_dot(parameters, 0.0, initial_dot));
  for (std::size_t axis = 0; axis < 3; ++axis) {
    EXPECT_DOUBLE_EQ(initial[axis], parameters.rho_0[axis]);
    EXPECT_LT(relative_error(asymptotic[axis], parameters.rho_inf[axis]), 1.0e-12);
    EXPECT_DOUBLE_EQ(
      initial_dot[axis],
      -parameters.l[axis] * (parameters.rho_0[axis] - parameters.rho_inf[axis]));
  }
}

TEST(Envelope, AnalyticDerivativeMatchesFivePointDifference)
{
  const auto parameters = envelope_parameters();
  constexpr double time_s = 1.5;
  constexpr double step = 1.0e-4;
  pregme::Vector3d minus_two{};
  pregme::Vector3d minus_one{};
  pregme::Vector3d plus_one{};
  pregme::Vector3d plus_two{};
  pregme::Vector3d analytic{};
  ASSERT_TRUE(pregme::envelope(parameters, time_s - 2.0 * step, minus_two));
  ASSERT_TRUE(pregme::envelope(parameters, time_s - step, minus_one));
  ASSERT_TRUE(pregme::envelope(parameters, time_s + step, plus_one));
  ASSERT_TRUE(pregme::envelope(parameters, time_s + 2.0 * step, plus_two));
  ASSERT_TRUE(pregme::envelope_dot(parameters, time_s, analytic));
  for (std::size_t axis = 0; axis < 3; ++axis) {
    const double finite_difference =
      (minus_two[axis] - 8.0 * minus_one[axis] + 8.0 * plus_one[axis] - plus_two[axis]) /
      (12.0 * step);
    EXPECT_LE(relative_error(analytic[axis], finite_difference), 1.0e-6);
  }
}

TEST(PresetTrajectory, InitialConditionsAndAnalyticDerivatives)
{
  const auto parameters = trajectory_parameters();
  pregme::Vector3d initial{};
  pregme::Vector3d initial_dot{};
  ASSERT_TRUE(pregme::preset_trajectory(parameters, 0.0, initial));
  ASSERT_TRUE(pregme::preset_trajectory_dot(parameters, 0.0, initial_dot));
  for (std::size_t axis = 0; axis < 3; ++axis) {
    EXPECT_NEAR(initial[axis], parameters.beta_0[axis], 1.0e-12);
    EXPECT_NEAR(initial_dot[axis], parameters.beta_dot_0[axis], 1.0e-12);
  }

  constexpr double time_s = 1.5;
  constexpr double step = 1.0e-4;
  std::array<pregme::Vector3d, 4> beta{};
  std::array<pregme::Vector3d, 4> beta_dot{};
  const std::array<double, 4> times{{
    time_s - 2.0 * step, time_s - step, time_s + step, time_s + 2.0 * step}};
  for (std::size_t index = 0; index < times.size(); ++index) {
    ASSERT_TRUE(pregme::preset_trajectory(parameters, times[index], beta[index]));
    ASSERT_TRUE(pregme::preset_trajectory_dot(parameters, times[index], beta_dot[index]));
  }
  pregme::Vector3d analytic_dot{};
  pregme::Vector3d analytic_ddot{};
  ASSERT_TRUE(pregme::preset_trajectory_dot(parameters, time_s, analytic_dot));
  ASSERT_TRUE(pregme::preset_trajectory_ddot(parameters, time_s, analytic_ddot));
  for (std::size_t axis = 0; axis < 3; ++axis) {
    const double numerical_dot =
      (beta[0][axis] - 8.0 * beta[1][axis] + 8.0 * beta[2][axis] - beta[3][axis]) /
      (12.0 * step);
    const double numerical_ddot =
      (beta_dot[0][axis] - 8.0 * beta_dot[1][axis] + 8.0 * beta_dot[2][axis] -
      beta_dot[3][axis]) / (12.0 * step);
    EXPECT_LE(relative_error(analytic_dot[axis], numerical_dot), 1.0e-6);
    EXPECT_LE(relative_error(analytic_ddot[axis], numerical_ddot), 1.0e-6);
  }
}

TEST(PresetTrajectory, SmallCUsesRemovableLimit)
{
  auto parameters = trajectory_parameters();
  parameters.c = {1.0e-9, 1.0e-9, 1.0e-9};
  pregme::Vector3d b{};
  ASSERT_TRUE(pregme::preset_trajectory_b(parameters, b));
  for (const double time_s : {0.1, 1.0, 5.0}) {
    pregme::Vector3d actual{};
    ASSERT_TRUE(pregme::preset_trajectory(parameters, time_s, actual));
    for (std::size_t axis = 0; axis < 3; ++axis) {
      const double limit =
        (parameters.beta_0[axis] + b[axis] * time_s) *
        std::exp(-parameters.l[axis] * time_s);
      EXPECT_LT(relative_error(actual[axis], limit), 1.0e-8);
    }
  }
}

TEST(EnvelopeAndPresetTrajectory, InvalidParametersAndTimesAreRejected)
{
  pregme::Vector3d output{{9.0, 9.0, 9.0}};
  auto envelope = envelope_parameters();
  envelope.rho_0[0] = envelope.rho_inf[0];
  EXPECT_FALSE(pregme::is_valid(envelope));
  EXPECT_FALSE(pregme::envelope(envelope, 1.0, output));
  envelope = envelope_parameters();
  envelope.rho_inf[1] = 0.0;
  EXPECT_FALSE(pregme::is_valid(envelope));
  envelope = envelope_parameters();
  envelope.l[2] = -1.0;
  EXPECT_FALSE(pregme::is_valid(envelope));
  envelope = envelope_parameters();
  envelope.rho_0[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(pregme::is_valid(envelope));
  EXPECT_FALSE(pregme::envelope(envelope_parameters(), -0.1, output));
  EXPECT_FALSE(pregme::envelope(
    envelope_parameters(), std::numeric_limits<double>::infinity(), output));

  auto trajectory = trajectory_parameters();
  trajectory.c[0] = 0.0;
  EXPECT_FALSE(pregme::is_valid(trajectory));
  EXPECT_FALSE(pregme::preset_trajectory(trajectory, 1.0, output));
  trajectory = trajectory_parameters();
  trajectory.l[1] = 0.0;
  EXPECT_FALSE(pregme::is_valid(trajectory));
  trajectory = trajectory_parameters();
  trajectory.beta_0[2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(pregme::is_valid(trajectory));
  EXPECT_FALSE(pregme::preset_trajectory(trajectory_parameters(), -0.1, output));
}
