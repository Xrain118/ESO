#include <array>
#include <cmath>

#include <gtest/gtest.h>

#include "pregme_core/variable_gain.hpp"

TEST(VariableGain, ZeroAndSmallErrorSlope)
{
  constexpr double w = 0.5;
  constexpr double d = 5.0;
  EXPECT_DOUBLE_EQ(pregme::variable_gain(0.0, w, d), 0.0);
  const double expected = pregme::variable_gain_small_error_slope(w, d);
  const double actual = pregme::variable_gain(1.0e-8, w, d) / 1.0e-8;
  EXPECT_LT(std::abs(actual - expected) / expected, 1.0e-9);
}

TEST(VariableGain, IsOddAndStrictlyIncreasing)
{
  constexpr double w = 0.5;
  constexpr double d = 5.0;
  constexpr std::array<double, 5> errors{{1.0e-8, 0.1, 1.0, 20.0, 1.0e6}};
  for (const double error : errors) {
    EXPECT_NEAR(
      pregme::variable_gain(-error, w, d), -pregme::variable_gain(error, w, d), 1.0e-15);
  }

  double previous = pregme::variable_gain(0.0, w, d);
  for (int index = 1; index <= 20; ++index) {
    const double error = static_cast<double>(index) * 0.5;
    const double current = pregme::variable_gain(error, w, d);
    EXPECT_GT(current, previous);
    previous = current;
  }
}

TEST(VariableGain, LargeErrorsRemainFinite)
{
  for (const double error : {-1.0e300, 1.0e300}) {
    const double result = pregme::variable_gain(error, 0.5, 5.0);
    EXPECT_TRUE(std::isfinite(result));
    EXPECT_EQ(std::signbit(result), std::signbit(error));
  }
}

TEST(VariableGain, ZeroDReducesToLinearGain)
{
  for (const double error : {-10.0, -0.1, 0.0, 0.1, 10.0}) {
    EXPECT_DOUBLE_EQ(pregme::variable_gain(error, 0.5, 0.0), error / 0.5);
  }
}
