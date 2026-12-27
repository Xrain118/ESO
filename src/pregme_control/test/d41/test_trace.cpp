#include <gtest/gtest.h>
#include "pregme_control/hardware_observer.hpp"

namespace
{
using namespace pregme_control;
HardwareObserver observer()
{
  ShadowConfig config;
  config.calibration = {1.7, {.012, .001, 0, .001, .014, 0, 0, 0, .022}, 34, {1, 1, .4}};
  config.position = config.attitude = {{1, 1, 1}, {.5, .5, .5}, .5, 2, .002, .05};
  config.match_tolerance_us = 60000;
  config.input_timeout_ns = 150000000;
  d41::event = {};
  return HardwareObserver(config);
}

SourceSampleTime sample(int64_t stamp, int64_t received)
{
  SourceSampleTime t;
  t.accept(stamp, received, received, 150000);
  return t;
}

TEST(Trace, ExpiredCausalSelection)
{
  auto o = observer();
  o.rotation({1, 0, 0, 0}, sample(190000, 190000));
  o.thrust({0, 0, -.5}, sample(150000, 290000));
  o.thrust({0, 0, -.6}, sample(210000, 299000));
  EXPECT_FALSE(o.velocity({}, sample(200000, 200000), {300001, 300001}));
  EXPECT_EQ(d41::event.step.samples[1].stamp, 150000U);
  EXPECT_EQ(d41::event.step.samples[1].budget, 10000);
  EXPECT_FALSE(d41::event.step.computed);
}

TEST(Trace, StaleMonotonicHold)
{
  auto o = observer();
  o.torque({.1, 0, 0}, sample(150000, 290000));
  ASSERT_TRUE(o.omega({}, sample(195000, 290000), {290000, 290000}));
  const auto known = d41::event.step.known;
  d41::event = {};
  o.torque({.2, 0, 0}, sample(205000, 299000));
  EXPECT_FALSE(o.omega({}, sample(205000, 299000), {299999, 300001}));
  EXPECT_EQ(d41::event.step.samples[1].stamp, 205000U);
  EXPECT_EQ(d41::event.step.samples[4].stamp, 150000U);
  EXPECT_EQ(d41::event.step.held_known, known);
  EXPECT_FALSE(d41::event.step.computed);
}

TEST(Trace, InitDtFailureAndRestart)
{
  auto o = observer();
  for (auto t : {100000, 101000, 125000, 135000}) {
    d41::event = {};
    o.torque({.1, -.07, .01}, sample(t, t));
    auto ok = o.omega({}, sample(t, t), {t, t});
    EXPECT_EQ(ok, t != 101000);
    const auto & s = d41::event.step;
    EXPECT_TRUE(s.computed);
    EXPECT_EQ(s.status, t == 101000 ? 5 : t == 135000 ? 1 : 0);
    EXPECT_EQ(s.integrated, t == 135000);
    if (!ok) {o.reset();}
    if (t == 125000) {EXPECT_EQ(s.samples[3].stamp, 0U);}
  }
}
}  // namespace
