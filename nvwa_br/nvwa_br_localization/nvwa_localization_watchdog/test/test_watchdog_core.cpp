// 监视器核心的回归测试。
//
// 守的边界（按严重度）：
//   TF 源时间戳陈旧 -> LOST
//   连续错误配准     -> LOST
//   静止漂移 / 修正突跳 / 配准太慢 -> DEGRADED（各自具体原因）
//   **没有真实配准证据 -> DEGRADED + REGISTRATION_EVIDENCE_*（天花板）**
//
// 最后一条是本轮的核心：外围指标全绿只说明"没发现异常"，
// 不说明"配准成功、定位可信"。而且**没有任何人工开关**能替代证据。
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include "nvwa_localization_watchdog/watchdog_core.hpp"

using nvwa::watchdog::EvidenceSample;
using nvwa::watchdog::WatchdogCore;
using nvwa::watchdog::WatchdogParams;

namespace
{
constexpr const char * kMapId = "test-field-v3";

Eigen::Isometry3d at(double x, double y, double yaw = 0.0)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(x, y, 0.0);
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}

// 一条"看起来完全正常"的真实配准证据，绑定到给定 TF 时间戳。
EvidenceSample goodEvidence(double tf_stamp_s, double source_stamp_s = -1.0)
{
  const double source = source_stamp_s < 0.0 ? tf_stamp_s : source_stamp_s;
  EvidenceSample s;
  // 每次调用代表一次**独立**的配准尝试，序号必须递增，
  // 否则会被证据门正确地判成重放。
  static std::uint64_t seq = 0;
  s.sequence = ++seq;
  s.converged = true;
  s.iterations = 30;
  s.fitness_score = 0.02F;
  s.processing_time_ms = 45.0F;
  s.correspondences = 3000;
  s.inliers = 2700;
  s.inlier_ratio = 0.9F;
  s.source_points = 40000;
  s.target_points = 120000;
  s.pose_covariance.fill(0.0);
  s.pose_covariance[0] = 1e-4;
  s.pose_covariance[7] = 1e-4;
  s.pose_covariance[14] = 1e-4;
  s.pose_covariance[21] = 1e-5;
  s.pose_covariance[28] = 1e-5;
  s.pose_covariance[35] = 1e-5;
  s.prior_map_id = kMapId;
  s.source_stamp_s = source;
  s.tf_source_stamp_s = tf_stamp_s;
  return s;
}

// 带证据的修正：先喂一条与本次 TF 时间戳绑定的合格证据，再修正。
// 这样 refresh() 时证据既新鲜又与当前 TF 是同一帧。
void correctWithEvidence(
  WatchdogCore & core, const Eigen::Isometry3d & T, double stamp_s)
{
  core.onRegistrationEvidence(goodEvidence(stamp_s), stamp_s);
  core.onCorrection(T, stamp_s);
}

WatchdogCore coreWithMapId(const WatchdogParams & params = WatchdogParams())
{
  WatchdogCore core(params);
  core.setPriorMapId(kMapId);
  return core;
}
}  // namespace

TEST(Watchdog, StartsUninitialized)
{
  WatchdogCore core;
  EXPECT_EQ(core.report().state, 0);
  EXPECT_STREQ(core.report().reason, "NO_DATA");
  EXPECT_FALSE(core.report().has_tf);
}

// ---- A53-01：没有真实证据就没有可信认证 ----

TEST(Watchdog, NoEvidenceNeverReportsTracking)
{
  // 所有外围指标都"健康"：TF 在更新、无突跳、无漂移、周期正常。
  // 但配准是否成功**不可判定** —— 不许报 GLOBAL_TRACKING。
  auto core = coreWithMapId();
  for (int i = 0; i < 10; ++i) {
    core.onCorrection(at(0.02 * i, 0.01 * i), 1.0 + 0.05 * i);
  }
  EXPECT_EQ(core.report().state, 3) << "没发现异常 ≠ 定位可信";
  EXPECT_STREQ(core.report().reason, "REGISTRATION_EVIDENCE_MISSING");
  EXPECT_FALSE(core.report().evidence_verified);
  EXPECT_TRUE(core.report().has_tf) << "TF 是活的，但配准可信度仍是 UNKNOWN";
}

TEST(Watchdog, RealEvidenceEnablesTracking)
{
  auto core = coreWithMapId();
  double t = 1.0;
  for (int i = 0; i < 10; ++i) {
    correctWithEvidence(core, at(0.02 * i, 0.01 * i), t);
    t += 0.05;
  }
  EXPECT_EQ(core.report().state, 2);
  EXPECT_STREQ(core.report().reason, "OK");
  EXPECT_TRUE(core.report().evidence_verified);
}

TEST(Watchdog, EvidenceMustAccumulateBeforeTracking)
{
  // 滞回：只有一两帧合格证据不能立刻放行。
  auto core = coreWithMapId();
  correctWithEvidence(core, at(0.0, 0.0), 1.0);
  EXPECT_EQ(core.report().state, 3);
  EXPECT_STREQ(core.report().reason, "REGISTRATION_ACQUIRING");
}

TEST(Watchdog, WrongPriorMapBlocksTracking)
{
  auto core = coreWithMapId();
  for (int i = 0; i < 10; ++i) {
    EvidenceSample wrong = goodEvidence(1.0 + 0.05 * i);
    wrong.prior_map_id = "lab-sample-pcd";
    core.onRegistrationEvidence(wrong, 1.0 + 0.05 * i);
    core.onCorrection(at(0.02 * i, 0.0), 1.0 + 0.05 * i);
  }
  EXPECT_EQ(core.report().state, 3);
  EXPECT_STREQ(core.report().reason, "PRIOR_MAP_MISMATCH")
    << "用错先验图会得到自洽但完全错误的位姿";
  EXPECT_FALSE(core.report().evidence_verified);
}

TEST(Watchdog, DegenerateCovarianceBlocksTracking)
{
  auto core = coreWithMapId();
  for (int i = 0; i < 10; ++i) {
    EvidenceSample s = goodEvidence(1.0 + 0.05 * i);
    s.pose_covariance[0] = 1.0;   // 退化方向：这个方向上完全是猜的
    core.onRegistrationEvidence(s, 1.0 + 0.05 * i);
    core.onCorrection(at(0.02 * i, 0.0), 1.0 + 0.05 * i);
  }
  EXPECT_EQ(core.report().state, 3);
  // 原因码由数学库给出，比笼统的 POSITION_DEGENERATE 更能定位问题
  EXPECT_STREQ(core.report().reason, "COV_POSITION_VARIANCE_HIGH");
}

TEST(Watchdog, StaleEvidenceBlocksTracking)
{
  auto core = coreWithMapId();
  // 证据采于 1.0，之后只有 TF 在更新
  for (int i = 0; i < 3; ++i) {
    core.onRegistrationEvidence(goodEvidence(1.0), 1.0);
  }
  for (int i = 0; i < 10; ++i) {
    core.onCorrection(at(0.02 * i, 0.0), 1.0 + 0.1 * i);
  }
  EXPECT_EQ(core.report().state, 3);
  EXPECT_STREQ(core.report().reason, "REGISTRATION_EVIDENCE_STALE");
}

TEST(Watchdog, IdentityFramesAreOnlyDiagnostic)
{
  // 连续 40 帧恰好单位阵，既可能是"配准成功且恰在初始位姿"，
  // 也可能是"从未配准"。它无法区分两者，**不能**决定健康状态。
  const int frames = WatchdogParams{}.identity_correction_frames;

  auto no_evidence = coreWithMapId();
  for (int i = 0; i < frames; ++i) {
    no_evidence.onCorrection(at(0.0, 0.0), 1.0 + 0.05 * i);
  }
  EXPECT_EQ(no_evidence.report().identity_frames, frames) << "诊断量要照常累计";
  EXPECT_NE(no_evidence.report().state, 1)
    << "不得仅凭单位阵判定 ODOM_ONLY（那是把不可判定的东西当结论）";
  EXPECT_STREQ(no_evidence.report().reason, "REGISTRATION_EVIDENCE_MISSING");

  auto with_evidence = coreWithMapId();
  for (int i = 0; i < frames; ++i) {
    correctWithEvidence(with_evidence, at(0.0, 0.0), 1.0 + 0.05 * i);
  }
  EXPECT_NE(with_evidence.report().state, 1) << "单位阵也不能证明配准失败";
}

TEST(Watchdog, SmallCorrectionsStayTracking)
{
  auto core = coreWithMapId();
  double t = 1.0;
  for (int i = 0; i < 10; ++i) {
    correctWithEvidence(core, at(0.01 * i, 0.0), t);
    t += 0.1;
  }
  EXPECT_EQ(core.report().state, 2);
  EXPECT_EQ(core.report().jump_count, 0u);
}

TEST(Watchdog, BigCorrectionIsFlaggedAsJump)
{
  auto core = coreWithMapId();
  correctWithEvidence(core, at(0, 0), 1.0);
  correctWithEvidence(core, at(2.0, 0), 1.1);   // 一次修正 2 m
  EXPECT_EQ(core.report().jump_count, 1u);
  EXPECT_EQ(core.report().state, 3);
  EXPECT_STREQ(core.report().reason, "CORRECTION_JUMP");
}

TEST(Watchdog, YawJumpIsFlagged)
{
  auto core = coreWithMapId();
  correctWithEvidence(core, at(0, 0, 0.0), 1.0);
  correctWithEvidence(core, at(0, 0, 45.0 * M_PI / 180.0), 1.1);
  EXPECT_EQ(core.report().jump_count, 1u);
  EXPECT_GT(core.report().last_correction_yaw_deg, 20.0);
}

TEST(Watchdog, StaleTfIsLost)
{
  WatchdogParams p;
  p.tf_timeout_s = 0.5;
  auto core = coreWithMapId(p);
  correctWithEvidence(core, at(0, 0), 1.0);
  core.tick(2.0);   // 1 s 没更新
  EXPECT_TRUE(core.report().tf_stale);
  EXPECT_EQ(core.report().state, 4);
  EXPECT_STREQ(core.report().reason, "MAP_ODOM_STALE");
}

// ---- A-06.2：源时间戳年龄与接收年龄必须分开 ----

TEST(Watchdog, OldTfReadNowIsStillStale)
{
  // 源时间戳 1.0，但我们直到 3.0 才读到它。
  WatchdogParams p;
  p.tf_timeout_s = 0.5;
  auto core = coreWithMapId(p);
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
  auto core = coreWithMapId(p);
  core.onCorrection(at(0.1, 0), 1.0, 1.02);
  EXPECT_NEAR(core.report().tf_age_s, 0.02, 1e-9);
  EXPECT_NEAR(core.report().tf_receipt_age_s, 0.0, 1e-9);
  EXPECT_FALSE(core.report().tf_stale);
}

TEST(Watchdog, StaticDriftIsDetected)
{
  WatchdogParams p;
  p.static_frames = 3;
  p.static_drift_limit_m = 0.1;
  auto core = coreWithMapId(p);

  for (int i = 0; i < 3; ++i) {
    core.onVelocity(0.0, 1.0 + 0.01 * i);
  }
  ASSERT_TRUE(core.report().stationary);

  // 车没动，但 map->odom 在缓慢修正（每帧 3 cm，累计越过 10 cm）
  for (int i = 0; i < 8; ++i) {
    correctWithEvidence(core, at(0.03 * i, 0.0), 1.1 + 0.1 * i);
  }
  EXPECT_GT(core.report().static_drift_m, 0.1);
  EXPECT_EQ(core.report().state, 3);
  EXPECT_STREQ(core.report().reason, "STATIC_DRIFT");
}

TEST(Watchdog, MotionResetsDriftAccumulation)
{
  WatchdogParams p;
  p.static_frames = 3;
  auto core = coreWithMapId(p);
  for (int i = 0; i < 3; ++i) {
    core.onVelocity(0.0, 1.0 + 0.01 * i);
  }
  correctWithEvidence(core, at(0.0, 0), 1.1);
  EXPECT_DOUBLE_EQ(core.report().static_drift_m, 0.0) << "锚点帧不该算漂移";
  correctWithEvidence(core, at(0.05, 0), 1.2);
  ASSERT_GT(core.report().static_drift_m, 0.0);

  core.onVelocity(0.5, 1.2);
  EXPECT_FALSE(core.report().stationary);
  EXPECT_DOUBLE_EQ(core.report().static_drift_m, 0.0);
}

TEST(Watchdog, NonFiniteCorrectionIsIgnored)
{
  auto core = coreWithMapId();
  core.onCorrection(at(0, 0), 1.0);
  const auto before = core.report().updates;

  Eigen::Isometry3d bad = Eigen::Isometry3d::Identity();
  bad.translation().x() = std::nan("");
  core.onCorrection(bad, 1.1);
  EXPECT_EQ(core.report().updates, before) << "非法修正不能计入更新次数";
}

TEST(Watchdog, ResetClearsEvidence)
{
  auto core = coreWithMapId();
  correctWithEvidence(core, at(0, 0), 1.0);
  core.reset();
  EXPECT_EQ(core.report().state, 0);
  EXPECT_EQ(core.report().updates, 0u);
  EXPECT_FALSE(core.report().has_tf);
  EXPECT_FALSE(core.report().evidence_verified)
    << "重置后必须重新拿证据，不能沿用旧的";
}

// ---- 安全回归 5：没有先验点云时，不得把初始 map->odom 当成重定位成功 ----

TEST(Watchdog, NoPriorMapNeverReportsTracking)
{
  WatchdogParams params;
  params.prior_map_available = false;
  auto core = coreWithMapId(params);

  for (int i = 0; i < 10; ++i) {
    correctWithEvidence(core, at(0.1 * i, 0.0), 1.0 + 0.1 * i);
  }
  EXPECT_EQ(core.report().state, 0) << "无先验图时必须 UNINITIALIZED";
  EXPECT_STREQ(core.report().reason, "PRIOR_MAP_MISSING");
  EXPECT_TRUE(core.report().has_tf) << "TF 是活的，但定位没成立";
}

TEST(Watchdog, IdentityRunResetsAfterRealCorrection)
{
  auto core = coreWithMapId();
  double t = 1.0;
  for (int i = 0; i < 5; ++i) {
    correctWithEvidence(core, at(0.0, 0.0), t);
    t += 0.05;
  }
  ASSERT_GT(core.report().identity_frames, 0);
  correctWithEvidence(core, at(0.05, 0.02), t);
  EXPECT_EQ(core.report().identity_frames, 0);
}

// ---- A-05：连续错误配准 ----

TEST(Watchdog, SingleCorrectionJumpIsOnlyDegraded)
{
  auto core = coreWithMapId();
  correctWithEvidence(core, at(0, 0), 1.0);
  correctWithEvidence(core, at(0.9, 0), 1.1);   // 单次突跳：可能只是重定位收敛
  EXPECT_EQ(core.report().state, 3);
  EXPECT_STREQ(core.report().reason, "CORRECTION_JUMP");
  EXPECT_EQ(core.report().consecutive_bad, 1);
}

TEST(Watchdog, ConsecutiveCorrectionJumpsEscalateToLost)
{
  auto core = coreWithMapId();
  correctWithEvidence(core, at(0, 0), 1.0);
  for (int i = 1; i <= 3; ++i) {
    correctWithEvidence(core, at(0.9 * i, 0), 1.0 + 0.1 * i);
  }
  EXPECT_EQ(core.report().state, 4) << "连续突跳说明配准一直在锁错，不能再跑";
  EXPECT_STREQ(core.report().reason, "CONSECUTIVE_BAD_CORRECTIONS");
}

TEST(Watchdog, GoodCorrectionResetsConsecutiveBadCounter)
{
  auto core = coreWithMapId();
  correctWithEvidence(core, at(0, 0), 1.0);
  correctWithEvidence(core, at(0.9, 0), 1.1);   // 坏
  correctWithEvidence(core, at(1.0, 0), 1.2);   // 好（跳 0.1 m，在阈值内）
  EXPECT_EQ(core.report().consecutive_bad, 0);
}

TEST(Watchdog, NearIdentityCorrectionCountsAsRealRegistration)
{
  auto core = coreWithMapId();
  core.onCorrection(at(1e-6, 1e-6), 1.0);
  EXPECT_EQ(core.report().identity_frames, 0)
    << "1e-6 m 的修正不是初始位姿直发";
}

TEST(Watchdog, ExactIdentityCorrectionAccumulatesFingerprint)
{
  auto core = coreWithMapId();
  for (int i = 0; i < 5; ++i) {
    core.onCorrection(at(0, 0), 1.0 + 0.1 * i);
  }
  EXPECT_EQ(core.report().identity_frames, 5);
}

// ---- A-06.1：滑动窗口统计 ----

TEST(Watchdog, PeriodStatisticsUseSlidingWindow)
{
  auto core = coreWithMapId();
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
  auto core = coreWithMapId();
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
  auto core = coreWithMapId();
  core.onCorrection(at(0, 0), 1.0);
  core.onCorrection(at(0, 0), 5.0);   // 一个巨大的周期，但样本数不够
  EXPECT_NE(std::string(core.report().reason), std::string("REGISTRATION_SLOW"))
    << "样本不足时不能判配准太慢";
}

TEST(Watchdog, FastRegistrationStaysTracking)
{
  auto core = coreWithMapId();
  double t = 1.0;
  for (int i = 0; i < 20; ++i) {
    correctWithEvidence(core, at(0.01 * i, 0), t);
    t += 0.1;
  }
  EXPECT_EQ(core.report().state, 2);
  EXPECT_STREQ(core.report().reason, "OK");
}

// ---- A53-F07：证据成立时必须给出真实不确定度，而不是恒 NaN ----

TEST(Watchdog, VerifiedEvidencePublishesRealUncertainty)
{
  auto core = coreWithMapId();
  for (int i = 0; i < 10; ++i) {
    correctWithEvidence(core, at(0.02 * i, 0.0), 1.0 + 0.05 * i);
  }
  const auto r = core.report();
  ASSERT_EQ(r.state, 2) << r.reason;
  ASSERT_TRUE(r.evidence_verified);
  // 证据通过时必须给出真实数值：恒 NaN 会让下游永远无法做精确任务。
  EXPECT_TRUE(std::isfinite(r.position_std_m)) << "证据成立时不确定度不能是 UNKNOWN";
  EXPECT_TRUE(std::isfinite(r.yaw_std_rad));
  EXPECT_NEAR(r.position_std_m, 0.01, 1e-9);
  EXPECT_NEAR(r.yaw_std_rad, std::sqrt(1e-5), 1e-9);
}

TEST(Watchdog, RevokedEvidenceWithdrawsUncertainty)
{
  // 证据失效后不能留着上一次的精度值：那会让下游继续拿一份
  // 已经失效的精度去做塔体认证。
  auto core = coreWithMapId();
  for (int i = 0; i < 10; ++i) {
    correctWithEvidence(core, at(0.02 * i, 0.0), 1.0 + 0.05 * i);
  }
  ASSERT_TRUE(std::isfinite(core.report().position_std_m));

  EvidenceSample bad = goodEvidence(2.0);
  bad.converged = false;
  core.onRegistrationEvidence(bad, 2.0);
  core.onCorrection(at(0.3, 0.0), 2.0);
  const auto r = core.report();
  EXPECT_NE(r.state, 2);
  EXPECT_TRUE(std::isnan(r.position_std_m)) << "不可信时必须回到 UNKNOWN，不许留旧值";
  EXPECT_TRUE(std::isnan(r.yaw_std_rad));
}

// ---- A53-F09：四舵轮静止判定 ----

namespace
{
// 只喂速度、不喂修正，观察静止判定本身。
bool isStationaryAfter(WatchdogCore & core, const Eigen::Vector3d & linear,
  const Eigen::Vector3d & angular, double t0, int frames)
{
  for (int i = 0; i < frames; ++i) {
    core.onVelocity(linear, angular, t0 + 0.05 * i);
  }
  return core.report().stationary;
}
}  // namespace

TEST(Watchdog, PureLateralMotionIsNotStationary)
{
  // 四舵轮可以纯横移：vx=0 但 vy=1 m/s，车明明在动。
  auto core = coreWithMapId();
  const bool stationary = isStationaryAfter(
    core, Eigen::Vector3d(0.0, 1.0, 0.0), Eigen::Vector3d::Zero(), 1.0, 30);
  EXPECT_FALSE(stationary) << "只看 linear.x 会把纯横移误判成静止";
}

TEST(Watchdog, PureRotationIsNotStationary)
{
  // 原地旋转：线速度为 0，但角速度 1 rad/s。
  auto core = coreWithMapId();
  const bool stationary = isStationaryAfter(
    core, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, 1.0), 1.0, 30);
  EXPECT_FALSE(stationary) << "只看线速度会把原地转误判成静止";
}

TEST(Watchdog, DiagonalMotionIsNotStationary)
{
  auto core = coreWithMapId();
  const bool stationary = isStationaryAfter(
    core, Eigen::Vector3d(0.3, 0.3, 0.0), Eigen::Vector3d::Zero(), 1.0, 30);
  EXPECT_FALSE(stationary);
}

TEST(Watchdog, GenuinelyStillIsStationary)
{
  auto core = coreWithMapId();
  const bool stationary = isStationaryAfter(
    core, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 1.0, 30);
  EXPECT_TRUE(stationary);
}

TEST(Watchdog, OdomDropoutRevokesStationary)
{
  // 里程计断流后，最后一条"速度为 0"不能一直代表现在。
  auto core = coreWithMapId();
  ASSERT_TRUE(
    isStationaryAfter(
      core, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 1.0, 30));

  core.tick(1.0 + 0.05 * 29 + 5.0);   // 断流 5 秒
  const auto r = core.report();
  EXPECT_TRUE(r.odom_stale) << "必须能识别里程计断流";
  EXPECT_FALSE(r.stationary) << "断流后不许继续声称静止";
}

TEST(Watchdog, NonFiniteVelocityIsNotStationary)
{
  auto core = coreWithMapId();
  const bool stationary = isStationaryAfter(
    core, Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0),
    Eigen::Vector3d::Zero(), 1.0, 30);
  EXPECT_FALSE(stationary) << "非法速度不能推出静止";
}
