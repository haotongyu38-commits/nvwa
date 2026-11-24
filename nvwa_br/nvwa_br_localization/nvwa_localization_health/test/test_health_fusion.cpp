// 定位健康状态融合测试（A-03）。
//
// 核心命题：**任何一条来源说定位不可信，融合结果就必须不可信。**
// 在此之前 Watchdog 的全局漂移判定根本到不了底盘速度闸门。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "nvwa_localization_health/health_fusion.hpp"

namespace
{
using nvwa::localization::FusedHealth;
using nvwa::localization::FusionParams;
using nvwa::localization::HealthFusion;

constexpr int kUninitialized =
  static_cast<int>(nvwa::localization::HealthState::kUninitialized);
constexpr int kOdomOnly = static_cast<int>(nvwa::localization::HealthState::kOdomOnly);
constexpr int kTracking = static_cast<int>(nvwa::localization::HealthState::kGlobalTracking);
constexpr int kDegraded = static_cast<int>(nvwa::localization::HealthState::kDegraded);
constexpr int kLost = static_cast<int>(nvwa::localization::HealthState::kLost);

constexpr float kFinePos = 0.01F;
constexpr float kFineYaw = 0.005F;

HealthFusion both(int odom_state, int watchdog_state, double stamp_s = 1.0)
{
  HealthFusion fusion;
  fusion.onOdomHealth(odom_state, stamp_s, kFinePos, kFineYaw, true, true, "odom");
  fusion.onWatchdogHealth(watchdog_state, stamp_s, kFinePos, kFineYaw, true, true, "watchdog");
  return fusion;
}

TEST(HealthFusion, BothTrackingIsTracking)
{
  auto fusion = both(kTracking, kTracking);
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_EQ(static_cast<int>(out.state), kTracking);
  EXPECT_TRUE(out.odom_valid);
  EXPECT_TRUE(out.global_pose_valid);
}

TEST(HealthFusion, WatchdogVerdictReachesConsumers)
{
  // 这正是 A-03 的事故场景：Point-LIO 觉得自己好得很，
  // Watchdog 从 TF 上看到全局定位漂了。
  // 融合结果必须是 LOST——否则 Watchdog 白算。
  auto fusion = both(kTracking, kLost);
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_EQ(static_cast<int>(out.state), kLost)
    << "Watchdog 的漂移判定必须能传到底盘速度闸门";
  EXPECT_EQ(out.reason, "watchdog");
}

TEST(HealthFusion, WorseSourceWinsRegardlessOfOrder)
{
  auto fusion = both(kLost, kTracking);
  EXPECT_EQ(static_cast<int>(fusion.fuse(1.1).state), kLost);
}

TEST(HealthFusion, DegradedBeatsTracking)
{
  auto fusion = both(kTracking, kDegraded);
  EXPECT_EQ(static_cast<int>(fusion.fuse(1.1).state), kDegraded);
}

TEST(HealthFusion, OdomOnlyBeatsDegraded)
{
  // 严重度顺序：GLOBAL_TRACKING < DEGRADED < ODOM_ONLY < UNINITIALIZED < LOST
  auto fusion = both(kOdomOnly, kDegraded);
  EXPECT_EQ(static_cast<int>(fusion.fuse(1.1).state), kOdomOnly);
}

TEST(HealthFusion, MissingWatchdogIsUnknown)
{
  // 少一个来源就下结论，等于自己骗自己。
  HealthFusion fusion;
  fusion.onOdomHealth(kTracking, 1.0, kFinePos, kFineYaw, true, true, "odom");
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_EQ(static_cast<int>(out.state), kUninitialized);
  EXPECT_EQ(out.reason, "WATCHDOG_HEALTH_MISSING");
  EXPECT_FALSE(out.odom_valid) << "来源不全时不得声称有效";
}

TEST(HealthFusion, MissingOdomIsUnknown)
{
  HealthFusion fusion;
  fusion.onWatchdogHealth(kTracking, 1.0, kFinePos, kFineYaw, true, true, "watchdog");
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_EQ(static_cast<int>(out.state), kUninitialized);
  EXPECT_EQ(out.reason, "ODOM_HEALTH_MISSING");
}

TEST(HealthFusion, StaleWatchdogIsUnknown)
{
  HealthFusion fusion;
  fusion.onOdomHealth(kTracking, 1.5, kFinePos, kFineYaw, true, true, "odom");
  // 1.0 之后 Watchdog 停了：最后一条"健康"不能无限保鲜。
  fusion.onWatchdogHealth(kTracking, 1.0, kFinePos, kFineYaw, true, true, "watchdog");
  const FusedHealth out = fusion.fuse(1.5);
  EXPECT_EQ(static_cast<int>(out.state), kUninitialized);
  EXPECT_EQ(out.reason, "WATCHDOG_HEALTH_STALE");
}

TEST(HealthFusion, StaleOdomIsUnknown)
{
  HealthFusion fusion;
  fusion.onOdomHealth(kTracking, 1.0, kFinePos, kFineYaw, true, true, "odom");
  fusion.onWatchdogHealth(kTracking, 1.5, kFinePos, kFineYaw, true, true, "watchdog");
  const FusedHealth out = fusion.fuse(1.5);
  EXPECT_EQ(out.reason, "ODOM_HEALTH_STALE");
}

TEST(HealthFusion, FutureTimestampIsRejected)
{
  // 超前时间戳会让 age 变负，过期判定永远不成立。
  HealthFusion fusion;
  fusion.onOdomHealth(kTracking, 2.0, kFinePos, kFineYaw, true, true, "odom");
  fusion.onWatchdogHealth(kTracking, 1.0, kFinePos, kFineYaw, true, true, "watchdog");
  EXPECT_EQ(fusion.fuse(1.1).reason, "ODOM_TIMESTAMP_INVALID");
}

TEST(HealthFusion, NonFiniteStampIsNotRecorded)
{
  HealthFusion fusion;
  fusion.onOdomHealth(
    kTracking, std::numeric_limits<double>::quiet_NaN(), kFinePos, kFineYaw, true, true, "odom");
  fusion.onWatchdogHealth(kTracking, 1.0, kFinePos, kFineYaw, true, true, "watchdog");
  EXPECT_EQ(fusion.fuse(1.1).reason, "ODOM_HEALTH_MISSING");
}

TEST(HealthFusion, UnknownStateIsTreatedAsWorst)
{
  auto fusion = both(kTracking, 99);
  EXPECT_EQ(static_cast<int>(fusion.fuse(1.1).state), kLost);
}

TEST(HealthFusion, UnknownUncertaintyPropagates)
{
  // 一条来源说"不知道误差多大"，另一条说"误差很小"——
  // 不能因为后者看着还行就把未知平均掉。
  HealthFusion fusion;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  fusion.onOdomHealth(kTracking, 1.0, nan, nan, true, true, "odom");
  fusion.onWatchdogHealth(kTracking, 1.0, kFinePos, kFineYaw, true, true, "watchdog");
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_FALSE(std::isfinite(out.position_std_m)) << "未知不确定性必须传播为 NaN";
  EXPECT_FALSE(std::isfinite(out.yaw_std_rad));
}

TEST(HealthFusion, MeasuredUncertaintyTakesMax)
{
  HealthFusion fusion;
  fusion.onOdomHealth(kTracking, 1.0, 0.02F, 0.01F, true, true, "odom");
  fusion.onWatchdogHealth(kTracking, 1.0, 0.05F, 0.03F, true, true, "watchdog");
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_NEAR(out.position_std_m, 0.05, 1e-6);
  EXPECT_NEAR(out.yaw_std_rad, 0.03, 1e-6);
}

TEST(HealthFusion, ValidityIsConjunction)
{
  HealthFusion fusion;
  fusion.onOdomHealth(kTracking, 1.0, kFinePos, kFineYaw, true, true, "odom");
  fusion.onWatchdogHealth(kTracking, 1.0, kFinePos, kFineYaw, true, false, "watchdog");
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_TRUE(out.odom_valid);
  EXPECT_FALSE(out.global_pose_valid) << "任一来源说全局位姿无效，就不能声称有效";
}

TEST(HealthFusion, ResetClearsSources)
{
  auto fusion = both(kTracking, kTracking);
  fusion.reset(FusionParams{});
  EXPECT_EQ(fusion.fuse(1.1).reason, "ODOM_HEALTH_MISSING");
}

}  // namespace
