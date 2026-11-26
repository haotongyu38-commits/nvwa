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

TEST(HealthFusion, MissingComponentMakesTotalUnknownButComponentIsPublished)
{
  // 局部里程计分量没测出来时，**总数**必须是未知——不许拿配准那一份充数。
  //
  // 但配准分量本身是真实测得的，必须照常发布：否则下游只看到一个
  // 没有出处的 NaN，既不知道配准好不好，也不知道缺的是什么（A53-F07）。
  HealthFusion fusion;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  fusion.onOdomHealth(kTracking, 1.0, nan, nan, true, true, "odom");
  fusion.onWatchdogHealth(kTracking, 1.0, kFinePos, kFineYaw, true, true, "watchdog");
  const FusedHealth out = fusion.fuse(1.1);

  EXPECT_FALSE(std::isfinite(out.position_std_m)) << "缺一半分量时总数不能是数字";
  EXPECT_FALSE(out.uncertainty_complete);
  EXPECT_EQ(out.reason, "GLOBAL_UNCERTAINTY_INCOMPLETE");

  // 已经测出来的那一半必须看得见。
  EXPECT_NEAR(out.registration_position_std_m, kFinePos, 1e-6);
  EXPECT_NEAR(out.registration_yaw_std_rad, kFineYaw, 1e-6);
  EXPECT_FALSE(std::isfinite(out.odom_position_std_m)) << "缺的是里程计这一半";
}

TEST(HealthFusion, ComponentsAreComposedNotMaxed)
{
  // 全局位姿 = map->odom ∘ odom->base，两个分量各自独立，
  // 合成用平方和开方；取 max 没有物理意义（那是两个不同坐标系的量）。
  HealthFusion fusion;
  fusion.onOdomHealth(kTracking, 1.0, 0.02F, 0.01F, true, true, "odom");
  fusion.onWatchdogHealth(kTracking, 1.0, 0.05F, 0.03F, true, true, "watchdog");
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_TRUE(out.uncertainty_complete);
  EXPECT_NEAR(out.position_std_m, std::sqrt(0.05 * 0.05 + 0.02 * 0.02), 1e-6);
  EXPECT_NEAR(out.yaw_std_rad, std::sqrt(0.03 * 0.03 + 0.01 * 0.01), 1e-6);
  EXPECT_NEAR(out.registration_position_std_m, 0.05, 1e-6);
  EXPECT_NEAR(out.odom_position_std_m, 0.02, 1e-6);
}

TEST(HealthFusion, ValidityIsConjunction)
{
  // 两个来源各自**自洽**（状态与有效位不矛盾），但只有一个说全局位姿有效。
  // 合取语义：任一来源说无效，融合结果就不能声称有效。
  //
  // 注意不能再用 "state=TRACKING + global_pose_valid=false" 来构造这个场景：
  // 那是自相矛盾的输入，现在会被判成 contradiction 并整体作废
  // （见 TrackingWithoutGlobalValidIsContradiction）。
  HealthFusion fusion;
  fusion.onOdomHealth(kDegraded, 1.0, kFinePos, kFineYaw, true, true, "odom");
  fusion.onWatchdogHealth(kOdomOnly, 1.0, kFinePos, kFineYaw, true, false, "watchdog");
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

// ---- 纯里程计模式（没有先验图 / 没有 small_gicp / 没有 map->odom）----
//
// 这一组守的是一个具体的误报：没有先验图时不会起 small_gicp，Watchdog 报
// NO_DATA 且 odom_valid=false。若照常融合，"好用的里程计"会被判成无效、
// 状态被拉到 UNINITIALIZED —— 系统把唯一可用的定位否掉了。

namespace
{
HealthFusion odomOnlyDeployment(int odom_state, float pos_std = kFinePos, bool global_claim = true)
{
  nvwa::localization::FusionParams params;
  params.require_global_localization = false;
  HealthFusion fusion;
  fusion.reset(params);
  fusion.onOdomHealth(odom_state, 1.0, pos_std, kFineYaw, true, global_claim, "odom");
  return fusion;
}
}  // namespace

TEST(HealthFusionOdomOnly, AbsentWatchdogDoesNotPoisonOdom)
{
  // 只有里程计来源（Watchdog 根本没发），状态必须是 ODOM_ONLY 而不是 UNINITIALIZED。
  auto fusion = odomOnlyDeployment(kOdomOnly);
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_EQ(static_cast<int>(out.state), kOdomOnly)
    << "纯里程计模式下 Watchdog 缺位是预期，不是故障";
  EXPECT_TRUE(out.odom_valid) << "里程计好用时不能被判成无效";
  EXPECT_FALSE(out.global_pose_valid) << "纯里程计没有全局位姿";
}

TEST(HealthFusionOdomOnly, NeverReportsGlobalPose)
{
  // 即使里程计来源自称 GLOBAL_TRACKING，纯里程计部署也不放行：
  // 没有先验图就没有全局定位，这是事实而不是配置问题。
  auto fusion = odomOnlyDeployment(kTracking);
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_EQ(static_cast<int>(out.state), kOdomOnly) << "TRACKING 必须被降成 ODOM_ONLY";
  EXPECT_EQ(out.reason, "TRACKING_REQUIRES_PRIOR_MAP");
  EXPECT_FALSE(out.global_pose_valid);
}

TEST(HealthFusionOdomOnly, RealWatchdogFaultStillSurfaces)
{
  // 反过来：Watchdog 真的在报 LOST（说明重定位其实在跑且挂了），
  // 不能因为"纯里程计模式"把它藏起来。
  auto fusion = odomOnlyDeployment(kOdomOnly);
  fusion.onWatchdogHealth(kLost, 1.0, kFinePos, kFineYaw, true, true, "MAP_ODOM_STALE");
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_EQ(static_cast<int>(out.state), kLost);
  EXPECT_EQ(out.reason, "MAP_ODOM_STALE");
  EXPECT_FALSE(out.odom_valid) << "全局定位已失效时不能继续声称里程计可用";
}

TEST(HealthFusionOdomOnly, MissingOdomIsStillUnknown)
{
  // 里程计来源是**必需**的：它才是纯里程计模式的唯一信息源。
  nvwa::localization::FusionParams params;
  params.require_global_localization = false;
  HealthFusion fusion;
  fusion.reset(params);
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_EQ(static_cast<int>(out.state), kUninitialized);
  EXPECT_EQ(out.reason, "ODOM_HEALTH_MISSING");
}

TEST(HealthFusionOdomOnly, UnknownUncertaintyStillPropagates)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  auto fusion = odomOnlyDeployment(kOdomOnly, nan);
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_FALSE(std::isfinite(out.position_std_m)) << "未测量的误差必须传播成 NaN";
}

// ---- A53-F07：非法输入与自相矛盾的状态 ----

TEST(HealthFusion, NegativeStandardDeviationIsRejected)
{
  // 标准差只可能来自 sqrt，必然是 NaN 或 ≥0。负值说明上游搞错了，
  // 或者这个数字是编的——两者都不能采信。
  HealthFusion fusion;
  fusion.onOdomHealth(kTracking, 1.0, -0.01F, kFineYaw, true, true, "odom");
  fusion.onWatchdogHealth(kTracking, 1.0, kFinePos, kFineYaw, true, true, "watchdog");
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_EQ(out.reason, "ODOM_UNCERTAINTY_INVALID");
  EXPECT_EQ(static_cast<int>(out.state), kUninitialized);
  EXPECT_FALSE(std::isfinite(out.position_std_m));
}

TEST(HealthFusion, TrackingWithoutGlobalValidIsContradiction)
{
  // 自报 GLOBAL_TRACKING 却说全局位姿无效：来源内部就不一致，
  // 它的 state 不能采信。
  HealthFusion fusion;
  fusion.onOdomHealth(kTracking, 1.0, kFinePos, kFineYaw, true, true, "odom");
  fusion.onWatchdogHealth(kTracking, 1.0, kFinePos, kFineYaw, true, false, "watchdog");
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_STREQ(out.reason.c_str(), "WATCHDOG_STATE_VALIDITY_CONTRADICTION");
  EXPECT_NE(static_cast<int>(out.state), kTracking);
  EXPECT_FALSE(out.global_pose_valid);
}

TEST(HealthFusion, RegistrationComponentHiddenWhenGlobalInvalid)
{
  HealthFusion fusion;
  fusion.onOdomHealth(kOdomOnly, 1.0, kFinePos, kFineYaw, true, false, "odom");
  fusion.onWatchdogHealth(kOdomOnly, 1.0, kFinePos, kFineYaw, true, false, "watchdog");
  const FusedHealth out = fusion.fuse(1.1);
  EXPECT_FALSE(std::isfinite(out.registration_position_std_m)) << "没有全局位姿就没有配准分量";
  EXPECT_FALSE(out.global_pose_valid);
}
