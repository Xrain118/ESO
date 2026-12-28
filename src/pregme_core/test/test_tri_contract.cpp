#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <type_traits>

#include "pregme_core/tri_contract.hpp"

namespace
{
using pregme::classify_tri_reference;
using pregme::PositionReference;
using Kind = pregme::TriReferenceKind;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

static_assert(!std::is_convertible_v<
    pregme::TriNativeControlObservation, pregme::NativeControlObservation>);

TEST(TriContract, UnlockMoveStopRelock)
{
  PositionReference ref{};
  EXPECT_EQ(classify_tri_reference(ref), Kind::Invalid);
  ref.timestamp_us = 10000;
  ref.position_ned_m = {2.0, -3.0, -1.0};
  EXPECT_EQ(classify_tri_reference(ref), Kind::Complete);
  ref.position_ned_m = {kNan, kNan, -1.0};
  for (const double vx : {0.25, -0.25, 0.0}) {
    ref.timestamp_us += 10000;
    ref.velocity_ned_m_s[0] = vx;
    EXPECT_EQ(classify_tri_reference(ref), Kind::HorizontalPositionUnset);
    EXPECT_TRUE(std::isnan(ref.position_ned_m[0]) && std::isnan(ref.position_ned_m[1]));
  }
  ref.timestamp_us += 10000;
  ref.position_ned_m = {2.4, -3.2, -1.0};
  EXPECT_EQ(classify_tri_reference(ref), Kind::Complete);
}

TEST(TriContract, MissingPairMustBeExactlyTwoNaNs)
{
  PositionReference ref{};
  ref.timestamp_us = 1;
  for (const double x : {1.0, kNan, kInf, -kInf}) {
    for (const double y : {-2.0, kNan, kInf, -kInf}) {
      ref.position_ned_m = {x, y, -1.0};
      if (x == 1.0 && y == -2.0) {
        EXPECT_EQ(classify_tri_reference(ref), Kind::Complete);
      } else if (std::isnan(x) && std::isnan(y)) {
        EXPECT_EQ(classify_tri_reference(ref), Kind::HorizontalPositionUnset);
      } else {
        EXPECT_EQ(classify_tri_reference(ref), Kind::Invalid);
      }
    }
  }
}

TEST(TriContract, AnyOtherInvalidFieldOverridesHorizontalState)
{
  for (const double xy : {1.0, kNan}) {
    PositionReference ref{};
    ref.position_ned_m = {xy, xy, -1.0};
    EXPECT_EQ(classify_tri_reference(ref), Kind::Invalid);
    ref.timestamp_us = 1;
    for (auto * field : {
        &ref.position_ned_m[2], &ref.velocity_ned_m_s[0], &ref.velocity_ned_m_s[1],
        &ref.velocity_ned_m_s[2], &ref.acceleration_ned_m_s2[0], &ref.acceleration_ned_m_s2[1],
        &ref.acceleration_ned_m_s2[2], &ref.yaw_ned_rad, &ref.yawspeed_ned_rad_s})
    {
      const auto previous = *field;
      for (const double invalid : {kNan, kInf, -kInf}) {
        *field = invalid;
        EXPECT_EQ(classify_tri_reference(ref), Kind::Invalid);
      }
      *field = previous;
    }
  }
}
}  // namespace
