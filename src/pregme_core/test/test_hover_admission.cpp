#include <gtest/gtest.h>
#include <pregme_core/hover_admission.hpp>
#include <limits>

TEST(HoverAdmission, ContinuousConvergenceAndEveryDenial)
{
  pregme::HoverAdmissionConfig cfg; cfg.enabled=true;
  pregme::HoverAdmission gate(cfg);
  pregme::HoverAdmissionInputs in{};
  in.native_control=in.fresh=in.paired=in.reference_valid=in.observers_valid=true;
  in.sample_us=1000000;
  EXPECT_EQ(gate.update(in),pregme::HoverSettling);
  for(int i=0;i<100;++i) {EXPECT_EQ(gate.update(in),pregme::HoverSettling);}
  const auto settle = [&]() {
      const auto end=in.sample_us+1000000;
      while (in.sample_us<end) {in.sample_us+=10000;gate.update(in);}
      EXPECT_EQ(gate.update(in),0U);
    };
  settle();
  auto check=[&](pregme::HoverAdmissionInputs bad, std::uint32_t expected) {
      EXPECT_TRUE(gate.update(bad)&expected);
      EXPECT_EQ(gate.since_us(),0U);
      EXPECT_EQ(gate.update(in),pregme::HoverSettling);
      settle();
    };
  auto bad=in;bad.fresh=false;check(bad,pregme::HoverStaleInput);
  bad=in;bad.native_control=false;check(bad,pregme::HoverNativeControl);
  bad=in;bad.paired=false;check(bad,pregme::HoverNativePair);
  bad=in;bad.reference_valid=false;check(bad,pregme::HoverReference);
  bad=in;bad.position_innovation=.050001;check(bad,pregme::HoverObserver);
  bad=in;bad.attitude_innovation=.050001;check(bad,pregme::HoverObserver);
  bad=in;bad.speed=.200001;check(bad,pregme::HoverMotion);
  bad=in;bad.rate=std::numeric_limits<double>::quiet_NaN();check(bad,pregme::HoverMotion);
  bad=in;bad.sample_us--;check(bad,pregme::HoverStaleInput);
  in.sample_us += 60001;
  EXPECT_TRUE(gate.update(in)&pregme::HoverStaleInput);
  EXPECT_EQ(gate.since_us(),0U);
  gate.reset();EXPECT_EQ(gate.since_us(),0U);
  EXPECT_EQ(gate.update(in),pregme::HoverSettling);
}

TEST(HoverAdmission, DisabledAndInvalidConfigurationNeverAdmit)
{
  pregme::HoverAdmission gate;
  EXPECT_TRUE(gate.update({})&pregme::HoverDisabled);
  pregme::HoverAdmissionConfig cfg;cfg.enabled=true;cfg.duration_us=0;
  EXPECT_FALSE(pregme::is_valid(cfg));
  pregme::HoverAdmission invalid(cfg);
  EXPECT_TRUE(invalid.update({})&pregme::HoverDisabled);
}
