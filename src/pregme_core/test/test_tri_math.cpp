#include <algorithm>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>

#include <gtest/gtest.h>

#include "pregme_core/tri_math.hpp"
#include "pregme_core/types.hpp"
#include "pregme_core/variable_gain.hpp"

namespace
{
using namespace pregme;
using Status = TriSegmentStatus;
static_assert(!algorithm_ready());
constexpr Matrix3dRowMajor identity{1, 0, 0, 0, 1, 0, 0, 0, 1};
constexpr double maximum = std::numeric_limits<double>::max();
constexpr double invalid = std::numeric_limits<double>::quiet_NaN();
constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr int severe = FE_OVERFLOW | FE_INVALID | FE_DIVBYZERO;

constexpr TriPositionConfig fixture{
  {{0.1, 0.1, 0.1}, {0.5, 0.5, 0.5}, 0.5, 5, 0.001, 0.15},
  {{3, 3, 3}, {0.05, 0.05, 0.05}, {1, 1, 1}}, {5, 5, 5},
  {{3, 3, 3}, {3, 3, 3}}, 7.72};

TriPositionSample sample(std::uint64_t s, std::uint64_t t)
{
  TriPositionSample x{};
  x.timestamp_sample_us = s;
  x.reference.timestamp_us = t;
  x.thrust_ned = {0.125, -0.0625, -0.5};
  x.torque_frd = {0.125, -0.25, 0.5};
  x.velocity_ned_m_s = {0.1, -0.3, 0.02};
  return x;
}

TEST(TriMath, TimingAndDuplicatePayload)
{
  TriPositionSegments segments(fixture);
  EXPECT_EQ(segments.update(sample(0, 1)).status, Status::InvalidTimestamp);
  EXPECT_EQ(segments.update(sample(1, 0)).status, Status::InvalidTimestamp);
  ASSERT_EQ(segments.update(sample(1000, 2)).status, Status::Initialized);
  auto bad = sample(1000, 3);
  bad.thrust_ned[1] = invalid;
  EXPECT_EQ(segments.update(bad).status, Status::Duplicate);
  EXPECT_EQ(segments.update(sample(2000, 2)).status, Status::Duplicate);
  const auto a = segments.update(sample(2000, 3));
  ASSERT_TRUE(a.values);
  EXPECT_DOUBLE_EQ(a.values->elapsed_s, 0.001);
  EXPECT_EQ(segments.update(sample(152000, 4)).status, Status::Integrated);
  EXPECT_EQ(segments.update(sample(152999, 5)).status, Status::DtOutOfRange);
  EXPECT_EQ(segments.update(sample(153000, 6)).status, Status::Initialized);
  EXPECT_EQ(segments.update(sample(303001, 7)).status, Status::DtOutOfRange);
  EXPECT_EQ(segments.update(sample(303002, 6)).status, Status::TimestampRegression);
  EXPECT_EQ(segments.update(sample(303000, 8)).status, Status::TimestampRegression);
  EXPECT_EQ(segments.update(sample(303002, 8)).status, Status::Initialized);
  segments.reset();
  const auto end = std::numeric_limits<std::uint64_t>::max();
  EXPECT_EQ(segments.update(sample(end - 1000, end - 1)).status, Status::Initialized);
  EXPECT_EQ(segments.update(sample(end, end)).status, Status::Integrated);
  EXPECT_EQ(segments.update(sample(1, 1)).status, Status::TimestampRegression);
  segments.reset();
  EXPECT_EQ(segments.update(sample(1, 1)).status, Status::Initialized);
}

TEST(TriMath, OpenEnvelopeAndFreshRelock)
{
  for (double sign : {-1.0, 1.0}) {
    TriPositionSegments segments(fixture);
    auto x = sample(1, 1);
    x.position_ned_m[2] = std::nextafter(sign * 3.0, 0.0);
    ASSERT_TRUE(segments.update(x).values);
    auto y = sample(10001, 2);
    y.position_ned_m[2] = sign * 2.99;
    EXPECT_EQ(segments.update(y).status, Status::OutsideEnvelope);
    auto touch = sample(20001, 3);
    touch.position_ned_m[2] = sign * 3;
    EXPECT_EQ(segments.update(touch).status, Status::OutsideEnvelope);
    auto z = sample(30001, 4);
    z.velocity_ned_m_s[0] = sign * 0.8;
    const auto restarted = segments.update(z);
    ASSERT_TRUE(restarted.values);
    EXPECT_EQ(restarted.values->estimate.h, z.velocity_ned_m_s);
    EXPECT_EQ(restarted.values->tracking.sliding, Vector3d{});
    EXPECT_EQ(restarted.values->elapsed_s, 0);
  }
}

TEST(TriMath, InvalidConfigurationNeverStarts)
{
  for (double x : {0.0, -1.0, invalid, infinity}) {
    std::array<TriPositionConfig, 6> configs{};
    configs.fill(fixture);
    configs[0].mass_kg = x;
    configs[1].gains.gain[0] = x;
    configs[2].gains.lambda[1] = x;
    configs[3].c[2] = x;
    configs[4].envelope.rho_inf[2] = x;
    configs[5].eso.epsilon[1] = x;
    for (const auto & config : configs) {
      TriPositionSegments s(config);
      auto result = s.update(sample(1, 1));
      EXPECT_EQ(result.status, Status::InvalidConfiguration);
      EXPECT_FALSE(result.values);
    }
  }
}

TEST(TriMath, RejectsEveryInvalidInputWithoutStaleEstimate)
{
  for (double x : {invalid, infinity, -infinity}) {
    for (std::size_t i = 0; i < 12; ++i) {
      TriPositionSegments segments(fixture);
      ASSERT_TRUE(segments.update(sample(1, 1)).values);
      auto bad = sample(10001, 2);
      Vector3d * fields[] = {&bad.thrust_ned, &bad.torque_frd, &bad.velocity_ned_m_s, &bad.position_ned_m};
      (*fields[i / 3])[i % 3] = x;
      auto rejected = segments.update(bad);
      EXPECT_EQ(rejected.status, Status::InvalidInput);
      EXPECT_FALSE(rejected.values);
      EXPECT_EQ(segments.update(sample(10002, 3)).status, Status::Initialized);
    }
  }
}

TEST(TriMath, PaperOnlyDirectionAndGuard)
{
  EXPECT_FALSE(paper_desired_attitude({}, 0));
  EXPECT_FALSE(paper_desired_attitude({1e-12, 0, 0}, 1));
  EXPECT_FALSE(paper_desired_attitude({1, 0, 1e-13}, 0));
  EXPECT_FALSE(paper_desired_attitude({0, 0, 10}, invalid));
  ASSERT_EQ(paper_desired_attitude({0, 0, 10}, 0).value(), identity);
  const auto r = paper_desired_attitude({3, 0, 4}, 0);
  ASSERT_TRUE(r);
  const Matrix3dRowMajor expected{0.8, 0, 0.6, 0, 1, 0, -0.6, 0, 0.8};
  for (std::size_t i = 0; i < 9; ++i) {EXPECT_NEAR((*r)[i], expected[i], 1e-14);}
  // 即使控制力为零，Tri 的独立姿态和力矩仍有定义。
  EXPECT_TRUE(project_tri({}, {2, 3, 1}, identity));
}

TEST(TriMath, NearHalfTurnAndQuaternionSign)
{
  DirectControlSample x{};
  x.desired_rotation_ned_from_frd = identity;
  for (double offset : {0.0, -1e-8, 1e-8, -4e-8, 4e-8}) {
    const double angle = std::acos(-1.0) + offset;
    const double c = std::cos(angle), s = std::sin(angle);
    x.rotation_ned_from_frd = {1, 0, 0, 0, c, -s, 0, s, c};
    const auto a = evaluate_attitude(identity, fixture.gains, x);
    if (std::abs(offset) <= 1e-8) {
      EXPECT_FALSE(a);
    } else {
      ASSERT_TRUE(a);
      EXPECT_GT(a->q0, 1e-8);
      EXPECT_LT(a->qv[0] * offset, 0);
      EXPECT_TRUE(std::isfinite(a->torque_frd_nm[0]));
      EXPECT_NEAR(0.5 * a->q0 * a->torque_frd_nm[0], -9 * a->qv[0], 1e-12);
    }
  }
}

TEST(TriMath, InvalidAttitudeOrInertiaAndGyroCoupling)
{
  DirectControlSample x{};
  x.rotation_ned_from_frd = x.desired_rotation_ned_from_frd = identity;
  for (const double value : {0.0, -1.0, invalid, infinity}) {
    auto bad = identity;
    bad[0] = value;
    EXPECT_FALSE(evaluate_attitude(bad, fixture.gains, x));
    EXPECT_FALSE(rigid_body_acceleration(bad, {}, {}));
    EXPECT_FALSE(project_tri({}, {}, bad));
  }
  auto asymmetric = identity;
  asymmetric[1] = 2e-12;
  EXPECT_FALSE(evaluate_attitude(asymmetric, fixture.gains, x));
  x.desired_omega_dot_rad_s2[2] = invalid;
  EXPECT_FALSE(evaluate_attitude(identity, fixture.gains, x));
  const Matrix3dRowMajor full{2, 0.5, 0, 0.5, 3, 0.25, 0, 0.25, 4};
  const auto u = rigid_body_acceleration(full, {1, -2, 0.5}, {1.1875, -3, 4.375});
  ASSERT_TRUE(u);
  const Vector3d expected{1, -1, 2};
  for (std::size_t i = 0; i < 3; ++i) {EXPECT_NEAR((*u)[i], expected[i], 1e-14);}
}

TEST(TriMath, UnclippedProjectionIsNeverFedBack)
{
  const double beyond = std::nextafter(1.0, 2.0);
  for (double sign : {-1.0, 1.0}) {
    for (std::size_t i = 0; i < 6; ++i) {
      Vector3d u{}, tau{};
      auto & axis = i < 3 ? u[i] : tau[i - 3];
      axis = sign;
      EXPECT_TRUE(tri_native_inputs(u, tau));
      axis *= beyond;
      EXPECT_FALSE(tri_native_inputs(u, tau));
    }
  }
  const auto projection = project_tri({-197, 196, -98}, {38, 39, -25}, identity);
  ASSERT_TRUE(projection);
  EXPECT_TRUE(projection->positive_down);
  EXPECT_TRUE(projection->outside_unit_range[0]);
  EXPECT_TRUE(projection->outside_unit_range[4]);
  EXPECT_GT(projection->thrust_ned[0], 1);
  EXPECT_FALSE(tri_native_inputs(projection->thrust_ned, projection->torque_frd));
  const auto hover = evaluate_position(7.72, fixture.gains, {});
  ASSERT_TRUE(hover);
  EXPECT_DOUBLE_EQ(hover->t_ned_n[2], 7.72 * 9.80665);
  EXPECT_NEAR(hover->known_ned_m_s2[2], 0, 1e-14);
  const auto raw = project_tri(hover->t_ned_n, {}, identity).value();
  const auto known = tri_native_inputs(raw.thrust_ned, {}).value();
  EXPECT_NEAR(known.acceleration_ned_m_s2[2], 9.80665 * (1 - 7.72 / 8), 1e-14);
}

TEST(TriMath, FloatExceptionsAndNonrepresentableResults)
{
  std::feclearexcept(FE_ALL_EXCEPT);
  EXPECT_TRUE(std::isfinite(variable_gain(1e300, 0.5, 5)));
  EXPECT_EQ(std::fetestexcept(severe | FE_UNDERFLOW), 0);
  VariableGainEso observer(fixture.eso);
  ASSERT_TRUE(observer.update({maximum, 0, 0}, {}, 1).valid);
  const auto overflow = observer.update({-maximum, 0, 0}, {}, 10001);
  const int flags = std::fetestexcept(severe);
  std::feclearexcept(FE_ALL_EXCEPT);
  std::cout << "forced_overflow=" << bool(flags & FE_OVERFLOW) <<
    " invalid=" << bool(flags & FE_INVALID) << " divzero=" << bool(flags & FE_DIVBYZERO) << '\n';
  EXPECT_FALSE(overflow.valid);
  EXPECT_EQ(overflow.estimate.h, Vector3d{});
  EXPECT_TRUE(observer.needs_reset());
  EXPECT_EQ(observer.update({}, {}, 20001).status, EsoStatus::NeedsReset);
  observer.reset();
  EXPECT_TRUE(observer.update({}, {}, 1).valid);
  Vector3d keep{9, 8, 7};
  const auto before = keep;
  EXPECT_FALSE(variable_gain_eso_rk4_step(fixture.eso, {}, {}, {0, 0, maximum}, 0.01, keep));
  EXPECT_EQ(keep, before);
  DirectControlSample x{};
  x.position_error_ned_m = {0, maximum, 0};
  EXPECT_FALSE(evaluate_position(7.72, fixture.gains, x));
  std::feclearexcept(FE_ALL_EXCEPT);
}

TEST(TriMath, SegmentBudget)
{
  TriPositionSegments segments(fixture);
  auto x = sample(1, 1);
  x.thrust_ned = {0, 0, -9.80665 / 24.5};
  x.velocity_ned_m_s = {};
  ASSERT_TRUE(segments.update(x).values);
  using Clock = std::chrono::steady_clock;
  Clock::duration worst{};
  std::size_t completed = 0;
  constexpr std::size_t count = 200000;
  const auto start = Clock::now();
  for (std::size_t i = 0; i < count; ++i) {
    x.timestamp_sample_us += 10000;
    x.reference.timestamp_us += 10000;
    if (i % 1601 == 0) {segments.reset();}
    const auto begin = Clock::now();
    const auto result = segments.update(x);
    worst = std::max(worst, Clock::now() - begin);
    completed += result.values.has_value();
  }
  using Micro = std::chrono::duration<double, std::micro>;
  const double average = Micro(Clock::now() - start).count() / count;
  EXPECT_EQ(completed, count);
  EXPECT_LT(average, 10);
  std::cout << "segment average_us=" << average << " worst_us=" << Micro(worst).count() <<
    " sizeof(TriPositionSegments)=" << sizeof(segments) << '\n';
}
}  // namespace
