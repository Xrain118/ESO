#include <gtest/gtest.h>
#include "pregme_control/hardware_observer.hpp"

namespace
{
using namespace pregme_control;
ShadowConfig config()
{
  ShadowConfig c;
  c.calibration = {1.7, {.012, .001, 0, .001, .014, 0, 0, 0, .022}, 34, {1, 1, .4}};
  c.position = c.attitude = {{1, 1, 1}, {.5, .5, .5}, .5, 2, .002, .05};
  c.match_tolerance_us = 60000;
  c.input_timeout_ns = 150000000;
  return c;
}

SourceSampleTime at(int64_t stamp, int64_t wall = 0, int64_t steady = 0)
{
  SourceSampleTime t;
  t.accept(stamp, wall ? wall : stamp, steady ? steady : stamp, 150000);
  return t;
}

TEST(HardwareObserver, CausalFullTensorAndReset)
{
  HardwareObserver o(config());
  auto t = at(200000);
  o.thrust({0, 0, -.5}, t);
  o.rotation({1, 0, 0, 0}, t);
  o.torque({.1, 0, 0}, t);
  o.torque({0, 1, 0}, at(220000));
  ASSERT_TRUE(o.velocity({}, t, {220000, 220000}));
  ASSERT_TRUE(o.omega({}, t, {220000, 220000}));
  ASSERT_TRUE(o.omega({}, at(210000), {220000, 220000}));
  ASSERT_TRUE(o.velocity({}, at(220000), {220000, 220000}));
  EXPECT_EQ(o.attitude().actuation_sample_us, 200000U);
  EXPECT_TRUE(o.position().update.integrated);
  EXPECT_TRUE(o.attitude().update.integrated);
  EXPECT_LT(o.position().update.estimate.h[2], 0);
  EXPECT_LT(o.attitude().update.estimate.h[1], 0);
  o.reset();
  EXPECT_FALSE(o.attitude().update.valid);
  EXPECT_FALSE(o.velocity({}, at(230000), {230000, 230000}));
}

TEST(HardwareObserver, NewestReceiptCannotHideExpiredCausalHistory)
{
  HardwareObserver o(config());
  o.rotation({1, 0, 0, 0}, at(190000));
  o.thrust({0, 0, -.5}, at(150000, 290000, 290000));
  o.thrust({0, 0, -.6}, at(210000, 299000, 299000));
  EXPECT_FALSE(o.velocity({}, at(200000), {300001, 300001}));
  EXPECT_FALSE(o.position().update.valid);
}

TEST(HardwareObserver, ExpiredHeldTorqueCannotAdvanceRk4EvenIfReplaced)
{
  HardwareObserver o(config());
  o.torque({.1, 0, 0}, at(150000, 290000, 290000));
  ASSERT_TRUE(o.omega({}, at(195000), {290000, 290000}));
  o.torque({.2, 0, 0}, at(205000, 299000, 299000));
  EXPECT_TRUE(o.current({300000, 300000}));
  EXPECT_FALSE(o.omega({}, at(205000), {299999, 300001}));
  EXPECT_EQ(o.attitude().timestamp_sample_us, 195000U);
}
}  // namespace
