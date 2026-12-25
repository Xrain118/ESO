#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <sstream>

#include <gtest/gtest.h>

#include "attitude_eso_golden.hpp"
#include "position_eso_golden.hpp"
#include "pregme_core/eso.hpp"

namespace
{

pregme::EsoConfig make_config(
  const double alpha[3], const double epsilon[3], const double w, const double d,
  const double minimum_period_s, const double maximum_period_s)
{
  return pregme::EsoConfig{
    {alpha[0], alpha[1], alpha[2]},
    {epsilon[0], epsilon[1], epsilon[2]},
    w,
    d,
    minimum_period_s,
    maximum_period_s};
}

double compare_field(
  const double actual[3], const double expected[3], const std::size_t sample_index,
  const char * field)
{
  double maximum = 0.0;
  for (std::size_t axis = 0; axis < 3; ++axis) {
    const double difference = std::abs(actual[axis] - expected[axis]);
    maximum = std::max(maximum, difference);
    std::ostringstream trace;
    trace.precision(17);
    trace << "sample=" << sample_index << " field=" << field << " axis=" << axis <<
      " expected=" << expected[axis] << " actual=" << actual[axis] <<
      " difference=" << difference;
    SCOPED_TRACE(trace.str());
    EXPECT_LE(difference, 1.0e-12 + 1.0e-12 * std::abs(expected[axis]));
  }
  return maximum;
}

template<std::size_t SampleCount>
void run_golden(
  const pregme::test_data::EsoGoldenSample (&samples)[SampleCount],
  const pregme::EsoConfig & config, const char * channel)
{
  ASSERT_EQ(SampleCount, 1201U);
  pregme::VariableGainEso observer(config);
  double maximum_h = 0.0;
  double maximum_innovation = 0.0;
  double maximum_disturbance = 0.0;

  for (std::size_t index = 0; index < SampleCount; ++index) {
    const auto & sample = samples[index];
    const pregme::Vector3d y{{sample.y[0], sample.y[1], sample.y[2]}};
    const pregme::Vector3d u{{sample.u[0], sample.u[1], sample.u[2]}};
    const pregme::EsoUpdate update = observer.update(y, u, sample.timestamp_us);
    const auto expected_status = static_cast<pregme::EsoStatus>(sample.status);
    SCOPED_TRACE(::testing::Message() << "channel=" << channel << " sample=" << index);
    EXPECT_STREQ(pregme::to_string(update.status), pregme::to_string(expected_status));
    EXPECT_EQ(static_cast<std::uint8_t>(update.status), sample.status);
    EXPECT_EQ(update.integrated, sample.integrated);
    ASSERT_TRUE(update.valid);
    maximum_h = std::max(
      maximum_h, compare_field(update.estimate.h.data(), sample.h, index, "h"));
    maximum_innovation = std::max(
      maximum_innovation,
      compare_field(update.estimate.innovation.data(), sample.innovation, index, "innovation"));
    maximum_disturbance = std::max(
      maximum_disturbance,
      compare_field(
        update.estimate.disturbance_hat.data(), sample.disturbance_hat, index,
        "disturbance_hat"));

    if (index == 0U) {
      EXPECT_EQ(update.status, pregme::EsoStatus::Initialized);
      EXPECT_FALSE(update.integrated);
      for (std::size_t axis = 0; axis < 3; ++axis) {
        EXPECT_DOUBLE_EQ(update.estimate.h[axis], y[axis]);
        EXPECT_DOUBLE_EQ(update.estimate.innovation[axis], 0.0);
        EXPECT_DOUBLE_EQ(update.estimate.disturbance_hat[axis], 0.0);
      }
    } else {
      EXPECT_EQ(update.status, pregme::EsoStatus::Integrated);
      EXPECT_TRUE(update.integrated);
    }
  }
  EXPECT_LE(maximum_h, 1.0e-12);
  EXPECT_LE(maximum_innovation, 1.0e-12);
  EXPECT_LE(maximum_disturbance, 1.0e-12);
  std::cout.precision(17);
  std::cout << channel << " maximum absolute differences: h=" << maximum_h <<
    " innovation=" << maximum_innovation << " disturbance_hat=" << maximum_disturbance <<
    '\n';
}

}  // namespace

TEST(EsoGolden, PositionMatchesEveryM2Sample)
{
  using namespace pregme::test_data;
  const pregme::EsoConfig config = make_config(
    kPositionEsoAlpha, kPositionEsoEpsilon, kPositionEsoW, kPositionEsoD,
    kPositionEsoMinimumPeriodS, kPositionEsoMaximumPeriodS);
  run_golden(kPositionEsoSamples, config, "position");
}

TEST(EsoGolden, AttitudeMatchesEveryM2Sample)
{
  using namespace pregme::test_data;
  const pregme::EsoConfig config = make_config(
    kAttitudeEsoAlpha, kAttitudeEsoEpsilon, kAttitudeEsoW, kAttitudeEsoD,
    kAttitudeEsoMinimumPeriodS, kAttitudeEsoMaximumPeriodS);
  run_golden(kAttitudeEsoSamples, config, "attitude");
}
