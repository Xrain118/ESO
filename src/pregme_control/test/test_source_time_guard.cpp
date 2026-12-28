#include <cstdint>
#include <initializer_list>
#include <limits>

#include <gtest/gtest.h>
#include <pregme_control/source_time_guard.hpp>

namespace
{

using pregme_control::SourceTimeGuard;
using I64 = std::int64_t;
using U64 = std::uint64_t;
constexpr I64 wall = 1'700'000'010'000'000;
constexpr I64 steady = 10'000'000;
constexpr I64 offset = -1'700'000'000'000'000;
constexpr I64 second = 1'000'000;
constexpr I64 low = std::numeric_limits<I64>::min();
constexpr I64 high = std::numeric_limits<I64>::max();
constexpr U64 wrap = std::numeric_limits<U64>::max();

// 全部时刻与偏差均以微秒表示。两个本地时钟分别前进，无需修改系统时钟。
struct Sync
{
  explicit Sync(I64 elapsed)
  : now(wall + elapsed), mono(steady + elapsed), stamp(now - 1000), remote(now - 1500) {}

  void submit(SourceTimeGuard & guard) const
  {
    guard.observe(now, mono, stamp, remote, observed, estimated, rtt);
  }

  I64 now, mono;
  U64 stamp, remote;
  I64 observed{offset}, estimated{offset};
  std::uint32_t rtt{1000};
};

void expect_revoked(const Sync & bad)
{
  SourceTimeGuard guard;
  Sync(0).submit(guard);
  Sync(second).submit(guard);
  ASSERT_TRUE(guard.trusted(wall + second, steady + second));
  bad.submit(guard);
  EXPECT_FALSE(guard.trusted(bad.now, bad.mono));
}

TEST(SourceTimeGuard, AgeUsesSampleEvenWhenPublicationIsNew)
{
  constexpr I64 limit = 250'000;
  EXPECT_TRUE(SourceTimeGuard::fresh(wall, wall, wall, limit));
  EXPECT_TRUE(SourceTimeGuard::fresh(wall - limit, wall, wall, limit));
  EXPECT_FALSE(SourceTimeGuard::fresh(wall - limit - 1, wall, wall, limit));
  EXPECT_FALSE(SourceTimeGuard::fresh(wall - 6'945'000, wall - 1, wall, limit));
  EXPECT_FALSE(SourceTimeGuard::fresh(wall - 1, wall - 2, wall, limit));
  EXPECT_FALSE(SourceTimeGuard::fresh(wall - 1, wall + 1, wall, limit));
  EXPECT_FALSE(SourceTimeGuard::fresh(wall + 1, wall + 1, wall, limit));
}

TEST(SourceTimeGuard, InvalidOrExtremeTimestampsDoNotWrap)
{
  EXPECT_FALSE(SourceTimeGuard::fresh(0, 1, 10, 20));
  EXPECT_FALSE(SourceTimeGuard::fresh(1, 0, 10, 20));
  EXPECT_FALSE(SourceTimeGuard::fresh(1, 2, 10, -1));
  EXPECT_FALSE(SourceTimeGuard::fresh(1, 1, low, high));
  EXPECT_FALSE(SourceTimeGuard::fresh(wrap, wrap, high, high));
  EXPECT_FALSE(SourceTimeGuard::fresh(1, wrap, high, high));
  EXPECT_FALSE(SourceTimeGuard::fresh(1, 2, high, 250'000));
}

TEST(SourceTimeGuard, NeedsTwoSamplesAtStartupAndAfterExpiry)
{
  SourceTimeGuard guard;
  EXPECT_FALSE(guard.trusted(wall, steady));
  Sync(0).submit(guard);
  EXPECT_FALSE(guard.trusted(wall, steady));
  Sync(second).submit(guard);
  ASSERT_TRUE(guard.trusted(wall + second, steady + second));
  const Sync last(3'500'000);
  EXPECT_TRUE(guard.trusted(last.now, last.mono));
  EXPECT_FALSE(guard.trusted(last.now + 1, last.mono + 1));
  Sync(4 * second).submit(guard);
  EXPECT_FALSE(guard.trusted(wall + 4 * second, steady + 4 * second));
  Sync(5 * second).submit(guard);
  EXPECT_TRUE(guard.trusted(wall + 5 * second, steady + 5 * second));
}

TEST(SourceTimeGuard, SynchronizationSpacingHasTwoInclusiveBounds)
{
  for (I64 delta : {99'999, 100'000, 2'500'000, 2'500'001}) {
    SCOPED_TRACE(delta);
    SourceTimeGuard guard;
    Sync(0).submit(guard);
    const Sync next(delta);
    next.submit(guard);
    EXPECT_EQ(guard.trusted(next.now, next.mono), delta >= 100'000 && delta <= 2'500'000);
  }
}

TEST(SourceTimeGuard, SyncAgeSeparationAndRttLimits)
{
  SourceTimeGuard guard;
  Sync(0).submit(guard);
  Sync edge(second);
  edge.remote = edge.now - 250'000;
  edge.stamp = edge.now - 230'000;
  edge.rtt = 9999;
  edge.submit(guard);
  ASSERT_TRUE(guard.trusted(edge.now, edge.mono));

  for (bool first : {false, true}) {
    SCOPED_TRACE(first);
    Sync v(2 * second);
    auto & changed = first ? v.stamp : v.remote;
    auto & other = first ? v.remote : v.stamp;
    other = v.now - 245'000;
    changed = v.now - 250'001;
    expect_revoked(v);
    other = v.now - 21'000;
    changed = other + 20'001;
    expect_revoked(v);
    changed = v.now + 1;
    other = v.now - 500;
    expect_revoked(v);
    changed = wrap;
    expect_revoked(v);
    changed = 0;
    expect_revoked(v);
  }
  Sync slow(2 * second);
  slow.rtt = 10'000;
  expect_revoked(slow);
}

TEST(SourceTimeGuard, EachSyncStampMustAdvanceEvenWithinAgeLimit)
{
  const Sync prior(second);
  for (int back : {0, 1}) {
    SCOPED_TRACE(back);
    Sync v(second + 110'000);
    v.stamp = prior.stamp - back;
    v.remote = prior.remote + 100;
    expect_revoked(v);
    v.stamp = prior.stamp + 100;
    v.remote = prior.remote - back;
    expect_revoked(v);
  }
}

TEST(SourceTimeGuard, OffsetErrorAndEstimateJumpsAreDistinct)
{
  for (I64 sign : {-1, 1}) {
    SCOPED_TRACE(sign);
    SourceTimeGuard guard;
    Sync(0).submit(guard);
    Sync edge(second);
    edge.estimated += sign * 5000;
    edge.submit(guard);
    EXPECT_TRUE(guard.trusted(edge.now, edge.mono));

    Sync noisy(2 * second);
    noisy.observed += sign * 5001;
    expect_revoked(noisy);
    Sync jump(2 * second);
    jump.estimated = jump.observed = offset + sign * 5001;
    expect_revoked(jump);
  }
  Sync extreme(2 * second);
  extreme.observed = low;
  extreme.estimated = high;
  expect_revoked(extreme);
  extreme.observed = high;
  expect_revoked(extreme);
}

TEST(SourceTimeGuard, ClockStepRevokesTrustBetweenObservations)
{
  for (I64 sign : {-1, 1}) {
    SCOPED_TRACE(sign);
    SourceTimeGuard guard;
    Sync(0).submit(guard);
    Sync(second).submit(guard);
    EXPECT_TRUE(guard.trusted(wall + 2 * second + sign * 5000, steady + 2 * second));
    EXPECT_FALSE(guard.trusted(wall + 2 * second + 100 + sign * 5001, steady + 2 * second + 100));
    EXPECT_FALSE(guard.trusted(wall + 2 * second + 10'000, steady + 2 * second + 10'000));
    Sync jump(2 * second);
    jump.mono += sign * 5001;
    expect_revoked(jump);
  }
}

TEST(SourceTimeGuard, ClockRollbackAndOutOfRangeReadingsFailClosed)
{
  for (I64 bad : {second - 1, low, high}) {
    SCOPED_TRACE(bad);
    SourceTimeGuard guard;
    Sync(0).submit(guard);
    Sync(second).submit(guard);
    ASSERT_TRUE(guard.trusted(wall + second, steady + second));
    if (bad == second - 1) {
      EXPECT_FALSE(guard.trusted(wall + bad, steady + bad));
    } else {
      EXPECT_FALSE(guard.trusted(bad, bad));
    }
  }
}

TEST(SourceTimeGuard, RejectsImplausibleCommonOffset)
{
  for (const auto value : {low, high, I64{0}, -wall - 2 * second}) {
    SourceTimeGuard guard;
    for (const auto t : {I64{0}, second}) {
      Sync sample(t);
      sample.observed = sample.estimated = value;
      sample.submit(guard);
    }
    EXPECT_FALSE(guard.trusted(wall + second, steady + second));
  }
}

TEST(SourceTimeGuard, LateArrivalOnlyGetsRemainingBudget)
{
  pregme_control::SourceSampleTime sample;
  EXPECT_FALSE(sample.current(wall, steady));
  sample.accept(wall - 240000, wall, steady, 250000);
  EXPECT_TRUE(sample.current(wall + 10000, steady + 10000));
  EXPECT_FALSE(sample.current(wall + 10001, steady + 9000));
  EXPECT_FALSE(sample.current(wall + 9000, steady + 10001));
  EXPECT_FALSE(sample.current(wall, steady - 1));
  sample.rejected = true;
  EXPECT_FALSE(sample.current(wall, steady));
}

TEST(SourceTimeGuard, ReacquisitionFencesOldQueueAndRejectsCompressedSyncBursts)
{
  SourceTimeGuard guard;
  Sync(0).submit(guard);
  Sync(second).submit(guard);
  EXPECT_TRUE(guard.in_epoch(wall + second));
  guard.reset();
  EXPECT_FALSE(guard.in_epoch(wall + second));
  Sync(second + 100000).submit(guard);
  Sync(second + 300000).submit(guard);
  EXPECT_FALSE(guard.in_epoch(wall + second));
  EXPECT_TRUE(guard.in_epoch(wall + second + 300000));
  Sync delayed(second + 410000);
  delayed.stamp -= 109999;
  delayed.remote -= 109999;
  delayed.submit(guard);
  EXPECT_FALSE(guard.trusted(delayed.now, delayed.mono));
}

}  // namespace
