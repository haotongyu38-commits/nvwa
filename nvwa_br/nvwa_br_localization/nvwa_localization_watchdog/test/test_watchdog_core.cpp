// 监视器核心的回归测试。
//
// 守的边界：TF 陈旧必须报 LOST；单帧突跳必须报 DEGRADED；
// 静止时缓慢累积的修正必须报 DEGRADED（那是"慢慢漂"，最容易被忽略的一种）。
#include <gtest/gtest.h>

#include <cmath>

#include "nvwa_localization_watchdog/watchdog_core.hpp"

using nvwa::watchdog::WatchdogCore;
using nvwa::watchdog::WatchdogParams;

namespace
{
Eigen::Isometry3d at(double x, double y, double yaw = 0.0)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(x, y, 0.0);
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}
}  // namespace

TEST(Watchdog, StartsUninitialized)
{
  WatchdogCore core;
  EXPECT_EQ(core.report().state, 0);
  EXPECT_STREQ(core.report().reason, "NO_DATA");
  EXPECT_FALSE(core.report().has_tf);
}

TEST(Watchdog, FirstCorrectionIsTracking)
{
  WatchdogCore core;
  core.onCorrection(at(0, 0), 1.0);
  EXPECT_EQ(core.report().state, 2);
  EXPECT_STREQ(core.report().reason, "OK");
  EXPECT_EQ(core.report().updates, 1u);
}

TEST(Watchdog, SmallCorrectionsStayTracking)
{
  WatchdogCore core;
  for (int i = 0; i < 10; ++i) {
    core.onCorrection(at(0.01 * i, 0.0), 1.0 + 0.1 * i);
  }
  EXPECT_EQ(core.report().state, 2);
  EXPECT_EQ(core.report().jump_count, 0u);
}

TEST(Watchdog, BigCorrectionIsFlaggedAsJump)
{
  WatchdogCore core;
  core.onCorrection(at(0, 0), 1.0);
  core.onCorrection(at(2.0, 0), 1.1);  // 一次修正 2 m
  EXPECT_EQ(core.report().jump_count, 1u);
  EXPECT_EQ(core.report().state, 3);
  EXPECT_STREQ(core.report().reason, "CORRECTION_JUMP");
}

TEST(Watchdog, YawJumpIsFlagged)
{
  WatchdogCore core;
  core.onCorrection(at(0, 0, 0.0), 1.0);
  core.onCorrection(at(0, 0, 45.0 * M_PI / 180.0), 1.1);
  EXPECT_EQ(core.report().jump_count, 1u);
  EXPECT_GT(core.report().last_correction_yaw_deg, 20.0);
}

TEST(Watchdog, StaleTfIsLost)
{
  WatchdogParams p;
  p.tf_timeout_s = 0.5;
  WatchdogCore core(p);
  core.onCorrection(at(0, 0), 1.0);
  ASSERT_EQ(core.report().state, 2);

  core.tick(2.0);  // 1 s 没更新
  EXPECT_TRUE(core.report().tf_stale);
  EXPECT_EQ(core.report().state, 4);
  EXPECT_STREQ(core.report().reason, "MAP_ODOM_STALE");
}

TEST(Watchdog, StaticDriftIsDetected)
{
  WatchdogParams p;
  p.static_frames = 3;
  p.static_drift_limit_m = 0.1;
  WatchdogCore core(p);

  // 先静止
  for (int i = 0; i < 3; ++i) {
    core.onVelocity(0.0, 1.0 + 0.01 * i);
  }
  ASSERT_TRUE(core.report().stationary);

  // 车没动，但 map->odom 在缓慢修正（每帧 3 cm，累计越过 10 cm）
  for (int i = 0; i < 8; ++i) {
    core.onCorrection(at(0.03 * i, 0.0), 1.1 + 0.1 * i);
  }
  EXPECT_GT(core.report().static_drift_m, 0.1);
  EXPECT_EQ(core.report().state, 3);
  EXPECT_STREQ(core.report().reason, "STATIC_DRIFT");
}

TEST(Watchdog, MotionResetsDriftAccumulation)
{
  WatchdogParams p;
  p.static_frames = 3;
  WatchdogCore core(p);
  for (int i = 0; i < 3; ++i) {
    core.onVelocity(0.0, 1.0 + 0.01 * i);
  }
  // 进入静止后的第一帧只是立锚点，漂移仍为 0
  core.onCorrection(at(0.0, 0), 1.1);
  EXPECT_DOUBLE_EQ(core.report().static_drift_m, 0.0) << "锚点帧不该算漂移";
  // 第二帧开始才算相对锚点的漂移
  core.onCorrection(at(0.05, 0), 1.2);
  ASSERT_GT(core.report().static_drift_m, 0.0);

  // 车动了：累积漂移必须清零
  core.onVelocity(0.5, 1.2);
  EXPECT_FALSE(core.report().stationary);
  EXPECT_DOUBLE_EQ(core.report().static_drift_m, 0.0);
}

TEST(Watchdog, NonFiniteCorrectionIsIgnored)
{
  WatchdogCore core;
  core.onCorrection(at(0, 0), 1.0);
  const auto before = core.report().updates;

  Eigen::Isometry3d bad = Eigen::Isometry3d::Identity();
  bad.translation().x() = std::nan("");
  core.onCorrection(bad, 1.1);
  EXPECT_EQ(core.report().updates, before) << "非法修正不能计入更新次数";
}

TEST(Watchdog, ResetClearsState)
{
  WatchdogCore core;
  core.onCorrection(at(0, 0), 1.0);
  ASSERT_EQ(core.report().state, 2);
  core.reset();
  EXPECT_EQ(core.report().state, 0);
  EXPECT_EQ(core.report().updates, 0u);
  EXPECT_FALSE(core.report().has_tf);
}

// ---- 安全回归 5：没有先验点云时，不得把初始 map->odom 当成重定位成功 ----

TEST(Watchdog, NoPriorMapNeverReportsTracking)
{
  // 没有先验 PCD 时，small_gicp 仍会按固定频率发布 map->odom（值恒为 init_pose）。
  // TF 活着、时间戳在走，看起来一切正常——但一次配准都没发生。
  WatchdogParams params;
  params.prior_map_available = false;
  WatchdogCore core(params);

  // 即使修正量看起来"很健康"（非单位阵、无突跳），也不许报 TRACKING
  for (int i = 0; i < 10; ++i) {
    core.onCorrection(at(0.1 * i, 0.0), 1.0 + 0.1 * i);
  }
  EXPECT_EQ(core.report().state, 0) << "无先验图时必须 UNINITIALIZED";
  EXPECT_STREQ(core.report().reason, "PRIOR_MAP_MISSING");
  EXPECT_TRUE(core.report().has_tf) << "TF 是活的，但定位没成立";
}

TEST(Watchdog, IdentityCorrectionIsOdomOnly)
{
  // 有先验图配置，但 map->odom 恒为单位阵：只发布了初始位姿，没有真正配准。
  WatchdogCore core;
  const int frames = core.params().identity_correction_frames;
  for (int i = 0; i < frames; ++i) {
    core.onCorrection(at(0.0, 0.0), 1.0 + 0.05 * i);
  }
  EXPECT_EQ(core.report().state, 1) << "恒定单位修正只能是 ODOM_ONLY";
  EXPECT_STREQ(core.report().reason, "NO_GLOBAL_CORRECTION");
  EXPECT_EQ(core.report().identity_frames, frames);
}

TEST(Watchdog, RealCorrectionIsStillTracking)
{
  WatchdogCore core;
  for (int i = 0; i < 10; ++i) {
    core.onCorrection(at(0.02 * i, 0.01 * i), 1.0 + 0.05 * i);
  }
  EXPECT_EQ(core.report().state, 2);
  EXPECT_STREQ(core.report().reason, "OK");
  EXPECT_EQ(core.report().identity_frames, 0);
}

TEST(Watchdog, IdentityRunResetsAfterRealCorrection)
{
  WatchdogCore core;
  // 先来一段单位修正（未达阈值）
  for (int i = 0; i < 5; ++i) {
    core.onCorrection(at(0.0, 0.0), 1.0 + 0.05 * i);
  }
  ASSERT_GT(core.report().identity_frames, 0);
  // 一次真实修正就把连续计数清零
  core.onCorrection(at(0.05, 0.02), 1.5);
  EXPECT_EQ(core.report().identity_frames, 0);
  EXPECT_EQ(core.report().state, 2);
}
