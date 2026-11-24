// 观测时间契约（R3.2）。
//
// 最关键的一条：**处理时刻不许冒充观测时刻**。改造前 observe_top() 把 now_s()
// 当观测时刻写进事实，事实于是永远显示"刚刚采集"，处理延迟被掩盖。

#include "nvwa_facts/observation_time.hpp"

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

namespace {
using nvwa::facts::make_observation_time;
using nvwa::facts::ObservationTime;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}  // namespace

TEST(ObservationTime, ObservedValidOnlyForFinitePositiveStamp)
{
  ObservationTime time;
  EXPECT_FALSE(time.observed_valid());
  time.observed_at_s = 0.0;
  EXPECT_FALSE(time.observed_valid()) << "0 不是合法采集时刻（未初始化）";
  time.observed_at_s = kNaN;
  EXPECT_FALSE(time.observed_valid());
  time.observed_at_s = 1234.5;
  EXPECT_TRUE(time.observed_valid());
}

TEST(ObservationTime, LatencyIsNaNWhenEitherSideUnknown)
{
  ObservationTime time;
  time.observed_at_s = 100.0;
  EXPECT_TRUE(std::isnan(time.latency_s())) << "没有处理时刻就不能说延迟是 0";
  time.processed_at_s = 100.05;
  EXPECT_NEAR(time.latency_s(), 0.05, 1e-12);
}

TEST(ObservationTime, ProcessingEarlierThanCaptureIsIncoherent)
{
  // 处理时刻早于采集时刻 = 时钟域不对，或者时间戳被人覆盖过。
  ObservationTime time = make_observation_time(100.0, 100.01, 99.0, "wrist");
  EXPECT_FALSE(time.coherent(1.0)) << "负延迟超过容差必须判定不自洽";
}

TEST(ObservationTime, SmallClockJitterIsTolerated)
{
  ObservationTime time = make_observation_time(100.0, 100.001, 99.99, "wrist");
  EXPECT_TRUE(time.coherent(1.0, 0.05)) << "10ms 级抖动不该被当成错误";
}

TEST(ObservationTime, ExcessiveLatencyIsIncoherent)
{
  // 采集到处理隔了 3 秒：这不是"同一批数据"，用它的时间戳做同步没有意义。
  ObservationTime time = make_observation_time(100.0, 100.001, 103.0, "wrist");
  EXPECT_FALSE(time.coherent(0.5));
  EXPECT_TRUE(time.coherent(5.0));
}

TEST(ObservationTime, InvalidObservationIsNeverCoherent)
{
  ObservationTime time = make_observation_time(kNaN, 100.0, 100.0, "wrist");
  EXPECT_FALSE(time.coherent(10.0));
  EXPECT_TRUE(std::isnan(time.latency_s()));
}

TEST(ObservationTime, FrameIdIsCarriedAlongsideTheStamps)
{
  const ObservationTime time = make_observation_time(10.0, 10.01, 10.02, "camera_head_link");
  EXPECT_EQ(time.frame_id, std::string("camera_head_link"));
  EXPECT_TRUE(time.coherent(0.1));
}

TEST(ObservationTime, ProcessedTimeIsNotSubstitutedForObservedTime)
{
  // 钉住契约：只给处理时刻时，observed 必须仍是 NaN —— 不许自动填成处理时刻。
  ObservationTime time;
  time.processed_at_s = 100.0;
  EXPECT_FALSE(time.observed_valid());
  EXPECT_TRUE(std::isnan(time.observed_at_s));
}
