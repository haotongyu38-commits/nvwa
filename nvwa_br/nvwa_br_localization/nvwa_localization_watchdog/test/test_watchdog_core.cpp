// 监视器核心的回归测试。
//
// 守的边界（按严重度）：
//   TF 源时间戳陈旧 -> LOST
//   连续错误配准     -> LOST
//   静止漂移 / 修正突跳 / 配准太慢 -> DEGRADED（各自具体原因）
//   **没有配准证据   -> DEGRADED + REGISTRATION_UNVERIFIED（天花板）**
//
// 最后一条是本轮的核心：外围指标全绿只说明"没发现异常"，
// 不说明"配准成功、定位可信"。宁可暂时不放行，也不能伪造可信认证。
#include <gtest/gtest.h>

#include <cmath>
#include <string>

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

// 模拟"已经接入 RegistrationEvidence 接口"的场景。
//
// 默认参数下**永远**到不了 GLOBAL_TRACKING——这是有意的安全默认值。
// 想验证 TRACKING 分支就必须显式打开，这样"谁把默认值改回 true"会立刻红。
WatchdogParams evidenceParams()
{
  WatchdogParams p;
  p.registration_evidence_available = true;
  return p;
}
}  // namespace

TEST(Watchdog, StartsUninitialized)
{
  WatchdogCore core;
  EXPECT_EQ(core.report().state, 0);
  EXPECT_STREQ(core.report().reason, "NO_DATA");
  EXPECT_FALSE(core.report().has_tf);
}

// ---- A-05.1：没有配准证据时，天花板就是 DEGRADED ----

TEST(Watchdog, NoEvidenceNeverReportsTracking)
{
  // 所有外围指标都"健康"：TF 在更新、无突跳、无漂移、周期正常。
  // 但配准是否成功**不可判定** —— 不许报 GLOBAL_TRACKING。
  WatchdogCore core;  // 默认 registration_evidence_available = false
  for (int i = 0; i < 10; ++i) {
    core.onCorrection(at(0.02 * i, 0.01 * i), 1.0 + 0.05 * i);
  }
  EXPECT_EQ(core.report().state, 3) << "没发现异常 ≠ 定位可信";
  EXPECT_STREQ(core.report().reason, "REGISTRATION_UNVERIFIED");
  EXPECT_TRUE(core.report().has_tf) << "TF 是活的，但配准可信度仍是 UNKNOWN";
}

TEST(Watchdog, EvidenceEnablesTracking)
{
  WatchdogCore core(evidenceParams());
  for (int i = 0; i < 10; ++i) {
    core.onCorrection(at(0.02 * i, 0.01 * i), 1.0 + 0.05 * i);
  }
  EXPECT_EQ(core.report().state, 2);
  EXPECT_STREQ(core.report().reason, "OK");
}

TEST(Watchdog, IdentityFramesAreOnlyDiagnostic)
{
  // 连续 40 帧恰好单位阵，既可能是"配准成功且恰在初始位姿"，
  // 也可能是"从未配准"。它无法区分两者，**不能**决定健康状态。
  const WatchdogParams probe;
  const int frames = probe.identity_correction_frames;

  WatchdogCore no_evidence;
  for (int i = 0; i < frames; ++i) {
    no_evidence.onCorrection(at(0.0, 0.0), 1.0 + 0.05 * i);
  }
  EXPECT_EQ(no_evidence.report().identity_frames, frames) << "诊断量要照常累计";
  EXPECT_NE(no_evidence.report().state, 1)
    << "不得仅凭单位阵判定 ODOM_ONLY（那是把不可判定的东西当结论）";
  EXPECT_STREQ(no_evidence.report().reason, "REGISTRATION_UNVERIFIED");

  // 有证据时同样不因为单位阵而下结论。
  WatchdogCore with_evidence(evidenceParams());
  for (int i = 0; i < frames; ++i) {
    with_evidence.onCorrection(at(0.0, 0.0), 1.0 + 0.05 * i);
  }
  EXPECT_NE(with_evidence.report().state, 1) << "单位阵也不能证明配准失败";
}

TEST(Watchdog, FirstCorrectionIsTrackingWithEvidence)
{
  WatchdogCore core(evidenceParams());
  core.onCorrection(at(0, 0), 1.0);
  EXPECT_EQ(core.report().state, 2);
  EXPECT_STREQ(core.report().reason, "OK");
  EXPECT_EQ(core.report().updates, 1u);
}

TEST(Watchdog, SmallCorrectionsStayTracking)
{
  WatchdogCore core(evidenceParams());
  for (int i = 0; i < 10; ++i) {
    core.onCorrection(at(0.01 * i, 0.0), 1.0 + 0.1 * i);
  }
  EXPECT_EQ(core.report().state, 2);
  EXPECT_EQ(core.report().jump_count, 0u);
}

TEST(Watchdog, BigCorrectionIsFlaggedAsJump)
{
  WatchdogCore core(evidenceParams());
  core.onCorrection(at(0, 0), 1.0);
  core.onCorrection(at(2.0, 0), 1.1);  // 一次修正 2 m
  EXPECT_EQ(core.report().jump_count, 1u);
  EXPECT_EQ(core.report().state, 3);
  EXPECT_STREQ(core.report().reason, "CORRECTION_JUMP");
}

TEST(Watchdog, YawJumpIsFlagged)
{
  WatchdogCore core(evidenceParams());
  core.onCorrection(at(0, 0, 0.0), 1.0);
  core.onCorrection(at(0, 0, 45.0 * M_PI / 180.0), 1.1);
  EXPECT_EQ(core.report().jump_count, 1u);
  EXPECT_GT(core.report().last_correction_yaw_deg, 20.0);
}

TEST(Watchdog, StaleTfIsLost)
{
  WatchdogParams p = evidenceParams();
  p.tf_timeout_s = 0.5;
  WatchdogCore core(p);
  core.onCorrection(at(0, 0), 1.0);
  ASSERT_EQ(core.report().state, 2);

  core.tick(2.0);  // 1 s 没更新
  EXPECT_TRUE(core.report().tf_stale);
  EXPECT_EQ(core.report().state, 4);
  EXPECT_STREQ(core.report().reason, "MAP_ODOM_STALE");
}

// ---- A-06.2：源时间戳年龄与接收年龄必须分开 ----

TEST(Watchdog, OldTfReadNowIsStillStale)
{
  // 源时间戳 1.0，但我们直到 3.0 才读到它。
  // 用接收时间当采集时间的话，这份挂了两秒的旧位姿会看起来"刚刚更新"。
  WatchdogParams p;
  p.tf_timeout_s = 0.5;
  WatchdogCore core(p);
  core.onCorrection(at(0.1, 0), 1.0, 3.0);

  EXPECT_NEAR(core.report().tf_age_s, 2.0, 1e-9) << "源时间戳年龄";
  EXPECT_NEAR(core.report().tf_receipt_age_s, 0.0, 1e-9) << "接收年龄";
  EXPECT_TRUE(core.report().tf_stale) << "旧 TF 不会因为刚被读到就变新鲜";
  EXPECT_EQ(core.report().state, 4);
}

TEST(Watchdog, FreshTfHasBothAgesSmall)
{
  WatchdogParams p;
  p.tf_timeout_s = 0.5;
  WatchdogCore core(p);
  core.onCorrection(at(0.1, 0), 1.0, 1.02);
  EXPECT_NEAR(core.report().tf_age_s, 0.02, 1e-9);
  EXPECT_NEAR(core.report().tf_receipt_age_s, 0.0, 1e-9);
  EXPECT_FALSE(core.report().tf_stale);
}

TEST(Watchdog, StaticDriftIsDetected)
{
  WatchdogParams p = evidenceParams();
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
  WatchdogParams p = evidenceParams();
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
  WatchdogCore core(evidenceParams());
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
  WatchdogParams params = evidenceParams();
  params.prior_map_available = false;
  WatchdogCore core(params);

  for (int i = 0; i < 10; ++i) {
    core.onCorrection(at(0.1 * i, 0.0), 1.0 + 0.1 * i);
  }
  EXPECT_EQ(core.report().state, 0) << "无先验图时必须 UNINITIALIZED";
  EXPECT_STREQ(core.report().reason, "PRIOR_MAP_MISSING");
  EXPECT_TRUE(core.report().has_tf) << "TF 是活的，但定位没成立";
}

TEST(Watchdog, RealCorrectionIsStillTracking)
{
  WatchdogCore core(evidenceParams());
  for (int i = 0; i < 10; ++i) {
    core.onCorrection(at(0.02 * i, 0.01 * i), 1.0 + 0.05 * i);
  }
  EXPECT_EQ(core.report().state, 2);
  EXPECT_STREQ(core.report().reason, "OK");
  EXPECT_EQ(core.report().identity_frames, 0);
}

TEST(Watchdog, IdentityRunResetsAfterRealCorrection)
{
  WatchdogCore core(evidenceParams());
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

// ---- A-05：连续错误配准 ----
//
// 单次突跳只降级（可能只是重定位收敛），**连续**突跳才升级为 LOST。

TEST(Watchdog, SingleCorrectionJumpIsOnlyDegraded)
{
  WatchdogCore core;
  core.onCorrection(at(0, 0), 1.0);
  core.onCorrection(at(0.9, 0), 1.1);  // 单次突跳：可能只是重定位收敛
  EXPECT_EQ(core.report().state, 3);
  EXPECT_STREQ(core.report().reason, "CORRECTION_JUMP");
  EXPECT_EQ(core.report().consecutive_bad, 1);
}

TEST(Watchdog, ConsecutiveCorrectionJumpsEscalateToLost)
{
  WatchdogCore core;
  core.onCorrection(at(0, 0), 1.0);
  for (int i = 1; i <= 3; ++i) {
    core.onCorrection(at(0.9 * i, 0), 1.0 + 0.1 * i);
  }
  EXPECT_EQ(core.report().state, 4) << "连续突跳说明配准一直在锁错，不能再跑";
  EXPECT_STREQ(core.report().reason, "CONSECUTIVE_BAD_CORRECTIONS");
}

TEST(Watchdog, GoodCorrectionResetsConsecutiveBadCounter)
{
  WatchdogCore core(evidenceParams());
  core.onCorrection(at(0, 0), 1.0);
  core.onCorrection(at(0.9, 0), 1.1);  // 坏
  core.onCorrection(at(1.0, 0), 1.2);  // 好（跳 0.1 m，在阈值内）
  EXPECT_EQ(core.report().consecutive_bad, 0);
  EXPECT_EQ(core.report().state, 2);
}

TEST(Watchdog, NearIdentityCorrectionCountsAsRealRegistration)
{
  // identity 判据判的是**精确零**。真实配准在初始位姿附近给出 1e-6 m 的修正，
  // 那是一次真配准，不能被当成"初始位姿直发"。
  WatchdogCore core;
  core.onCorrection(at(1e-6, 1e-6), 1.0);
  EXPECT_EQ(core.report().identity_frames, 0)
    << "1e-6 m 的修正不是初始位姿直发";
}

TEST(Watchdog, ExactIdentityCorrectionAccumulatesFingerprint)
{
  // 反过来：恰好单位阵（init_pose 直发）必须被数出来。
  WatchdogCore core;
  for (int i = 0; i < 5; ++i) {
    core.onCorrection(at(0, 0), 1.0 + 0.1 * i);
  }
  EXPECT_EQ(core.report().identity_frames, 5);
}

// ---- A-06.1：滑动窗口统计 ----

TEST(Watchdog, PeriodStatisticsUseSlidingWindow)
{
  WatchdogCore core;
  core.onCorrection(at(0.1, 0), 1.0);
  core.onCorrection(at(0.1, 0), 1.1);
  core.onCorrection(at(0.1, 0), 1.3);
  EXPECT_NEAR(core.report().mean_period_s, 0.15, 1e-9);
  EXPECT_NEAR(core.report().max_period_s, 0.2, 1e-9);
  EXPECT_NEAR(core.report().p95_period_s, 0.2, 1e-9);
  EXPECT_EQ(core.report().period_samples, 2);
}

TEST(Watchdog, RecentSlownessIsNotMaskedByHistory)
{
  // 累积平均会掩盖性能退化：前 100 次很快，后面 25 次明显变慢，
  // 全部 125 个样本的均值只有 0.24 s（低于阈值 0.5 s）。
  // 滑动窗口只看最近 30 次，均值约 0.8 s —— 必须报出来。
  WatchdogCore core;
  double t = 1.0;
  core.onCorrection(at(0.0, 0), t);
  for (int i = 0; i < 100; ++i) {
    t += 0.1;
    core.onCorrection(at(0.001 * i, 0), t);
  }
  for (int i = 0; i < 25; ++i) {
    t += 0.8;
    core.onCorrection(at(0.001 * (100 + i), 0), t);
  }
  const double cumulative = (100 * 0.1 + 25 * 0.8) / 125.0;
  EXPECT_LT(cumulative, 0.5) << "前提：累积平均确实低于阈值";
  EXPECT_GT(core.report().mean_period_s, 0.5) << "滑动窗口必须反映最近的退化";
  EXPECT_EQ(core.report().state, 3);
  EXPECT_STREQ(core.report().reason, "REGISTRATION_SLOW");
}

TEST(Watchdog, SlowRegistrationNeedsEnoughSamples)
{
  // 启动阶段只有一两次更新，周期统计不可信，不能因此误报。
  WatchdogCore core;
  core.onCorrection(at(0, 0), 1.0);
  core.onCorrection(at(0, 0), 5.0);  // 一个巨大的周期，但样本数不够
  EXPECT_NE(std::string(core.report().reason), std::string("REGISTRATION_SLOW"))
    << "样本不足时不能判配准太慢";
}

TEST(Watchdog, FastRegistrationStaysTracking)
{
  WatchdogCore core(evidenceParams());
  // 20 次修正，每 0.1 s 一次（10 Hz）。
  for (int i = 0; i < 20; ++i) {
    core.onCorrection(at(0.01 * i, 0), 1.0 + 0.1 * i);
  }
  EXPECT_EQ(core.report().state, 2);
  EXPECT_STREQ(core.report().reason, "OK");
}
