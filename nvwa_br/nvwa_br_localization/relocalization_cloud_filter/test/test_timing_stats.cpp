// 配准/过滤耗时统计的回归测试（A06）。
//
// 分位数算错的后果很具体：以为 P95 是 200 ms、实际是 800 ms，
// 于是按 2 Hz 排了重定位，结果每五帧就丢一帧，而且现场表现为"偶尔定位跳一下"。
#include <gtest/gtest.h>

#include <limits>

#include "relocalization_cloud_filter/timing_stats.hpp"

using nvwa::relocalization::TimingStats;

TEST(TimingStats, EmptyReturnsZero)
{
  TimingStats stats;
  EXPECT_TRUE(stats.empty());
  EXPECT_EQ(stats.size(), 0u);
  EXPECT_DOUBLE_EQ(stats.p50(), 0.0);
  EXPECT_DOUBLE_EQ(stats.p95(), 0.0);
  EXPECT_DOUBLE_EQ(stats.p99(), 0.0);
}

TEST(TimingStats, SingleSampleIsAllQuantiles)
{
  TimingStats stats;
  stats.add(42.0);
  EXPECT_DOUBLE_EQ(stats.p50(), 42.0);
  EXPECT_DOUBLE_EQ(stats.p95(), 42.0);
  EXPECT_DOUBLE_EQ(stats.p99(), 42.0);
  EXPECT_DOUBLE_EQ(stats.min(), 42.0);
  EXPECT_DOUBLE_EQ(stats.max(), 42.0);
}

TEST(TimingStats, PercentilesAreMonotonic)
{
  TimingStats stats(100);
  for (int i = 1; i <= 100; ++i) {
    stats.add(static_cast<double>(i));
  }
  EXPECT_NEAR(stats.p50(), 50.5, 1.0);
  EXPECT_NEAR(stats.p95(), 95.05, 1.0);
  EXPECT_NEAR(stats.p99(), 99.01, 0.5);

  // 分位数必须单调，否则诊断会自相矛盾
  EXPECT_LE(stats.p50(), stats.p95());
  EXPECT_LE(stats.p95(), stats.p99());
  EXPECT_LE(stats.min(), stats.p50());
  EXPECT_LE(stats.p99(), stats.max());
}

TEST(TimingStats, TailLatencyIsVisible)
{
  // 99 帧 10 ms + 1 帧 2000 ms：平均值只有 ~30 ms，但尾部必须暴露真相。
  TimingStats stats(100);
  for (int i = 0; i < 99; ++i) {
    stats.add(10.0);
  }
  stats.add(2000.0);

  EXPECT_DOUBLE_EQ(stats.p50(), 10.0);
  EXPECT_GT(stats.max(), 1900.0);
  EXPECT_GT(stats.p99(), 10.0) << "P99 必须能看见尾延迟";
}

TEST(TimingStats, CapacityEvictsOldestSamples)
{
  TimingStats stats(3);
  for (double v : {1.0, 2.0, 3.0, 100.0, 200.0}) {
    stats.add(v);
  }
  EXPECT_EQ(stats.size(), 3u);
  // 只剩最近 3 个：3 / 100 / 200
  EXPECT_DOUBLE_EQ(stats.min(), 3.0);
  EXPECT_DOUBLE_EQ(stats.max(), 200.0);
  EXPECT_DOUBLE_EQ(stats.p50(), 100.0);
}

TEST(TimingStats, IgnoresInvalidValues)
{
  TimingStats stats;
  stats.add(std::numeric_limits<double>::quiet_NaN());
  stats.add(-5.0);
  stats.add(std::numeric_limits<double>::infinity());
  EXPECT_TRUE(stats.empty()) << "NaN/负值/Inf 都不许进样本";

  stats.add(10.0);
  EXPECT_EQ(stats.size(), 1u);
  EXPECT_DOUBLE_EQ(stats.p50(), 10.0);
}

TEST(TimingStats, ClearResetsEverything)
{
  TimingStats stats;
  stats.add(1.0);
  stats.add(2.0);
  stats.clear();
  EXPECT_TRUE(stats.empty());
  EXPECT_DOUBLE_EQ(stats.p95(), 0.0);
}

TEST(TimingStats, ZeroCapacityIsSafe)
{
  TimingStats stats(0);  // 配错也要能跑，不能崩
  stats.add(1.0);
  stats.add(2.0);
  EXPECT_LE(stats.size(), 1u);
}
