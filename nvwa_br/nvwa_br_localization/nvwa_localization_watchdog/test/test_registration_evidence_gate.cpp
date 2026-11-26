// 配准证据门的回归测试（A53-01 / F01～F04）。
//
// 守的核心命题：**只有真实证据能解锁可信，没有任何人工开关可以替代。**
// 下面每一条都对应一种"看起来没问题、其实没证据"的情形。
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include "nvwa_localization_watchdog/registration_evidence_gate.hpp"

using nvwa::watchdog::EvidencePolicy;
using nvwa::watchdog::EvidenceSample;
using nvwa::watchdog::EvidenceStatus;
using nvwa::watchdog::RegistrationEvidenceGate;

namespace
{
constexpr const char * kMapId = "field-2026-v3:sha256=abcdef";
constexpr double kTfStamp = 10.0;

double nan()
{
  return std::numeric_limits<double>::quiet_NaN();
}

// 每次配准尝试都有自己的序号。真实配准器每发起一次就 ++，
// 所以测试里也必须递增——否则这些"合格样本"会被正确地判定为重复重放。
std::uint64_t nextSequence()
{
  static std::uint64_t value = 1;
  return value++;
}

EvidenceSample goodEvidence(
  double tf_stamp_s = kTfStamp, double source_stamp_s = kTfStamp)
{
  EvidenceSample s;
  s.sequence = nextSequence();
  s.converged = true;
  s.iterations = 30;
  s.fitness_score = 0.02F;
  s.processing_time_ms = 45.0F;
  s.correspondences = 3000;
  s.inliers = 2700;                        // 2700/3000 = 0.9
  s.inlier_ratio = 0.9F;
  s.source_points = 40000;
  s.target_points = 120000;
  s.pose_covariance.fill(0.0);
  s.pose_covariance[0] = 1e-4;    // x
  s.pose_covariance[7] = 1e-4;    // y
  s.pose_covariance[14] = 1e-4;   // z
  s.pose_covariance[21] = 1e-5;   // roll
  s.pose_covariance[28] = 1e-5;   // pitch
  s.pose_covariance[35] = 1e-5;   // yaw
  s.prior_map_id = kMapId;
  s.source_stamp_s = source_stamp_s;
  s.tf_source_stamp_s = tf_stamp_s;
  return s;
}

RegistrationEvidenceGate gateWithMap(const EvidencePolicy & policy = EvidencePolicy{})
{
  RegistrationEvidenceGate gate(policy);
  gate.setExpectedMapId(kMapId);
  return gate;
}

// 喂够 good_frames_to_verify 次合格采样，让门进入 verified。
void verify(RegistrationEvidenceGate & gate, double now_s = kTfStamp + 0.05)
{
  for (int i = 0; i < gate.policy().good_frames_to_verify; ++i) {
    gate.onEvidence(goodEvidence(), now_s);
  }
}
}  // namespace

TEST(EvidenceGate, MissingEvidenceIsNotVerified)
{
  auto gate = gateWithMap();
  const auto v = gate.verdict(kTfStamp, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kMissing);
  EXPECT_FALSE(v.verified);
  EXPECT_STREQ(v.reason, "REGISTRATION_EVIDENCE_MISSING");
}

TEST(EvidenceGate, ValidEvidenceVerifiesAfterHysteresis)
{
  auto gate = gateWithMap();
  const int need = gate.policy().good_frames_to_verify;
  ASSERT_GE(need, 2) << "滞回至少 2 帧才有意义（防单帧抖动）";

  for (int i = 0; i < need - 1; ++i) {
    gate.onEvidence(goodEvidence(), kTfStamp + 0.01);
  }
  auto v = gate.verdict(kTfStamp + 0.02, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kAcquiring) << "帧数不够时不能直接放行";
  EXPECT_FALSE(v.verified);

  gate.onEvidence(goodEvidence(), kTfStamp + 0.03);
  v = gate.verdict(kTfStamp + 0.04, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kValid);
  EXPECT_TRUE(v.verified);
  EXPECT_STREQ(v.reason, "OK");
}

TEST(EvidenceGate, SingleBadSampleRevokesImmediately)
{
  auto gate = gateWithMap();
  verify(gate);
  ASSERT_TRUE(gate.verdict(kTfStamp + 0.05, kTfStamp).verified);

  EvidenceSample bad = goodEvidence();
  bad.converged = false;
  gate.onEvidence(bad, kTfStamp + 0.06);
  const auto v = gate.verdict(kTfStamp + 0.07, kTfStamp);
  EXPECT_FALSE(v.verified) << "一次不合格必须立刻撤销，不能等它自己好";
  EXPECT_EQ(v.status, EvidenceStatus::kNotConverged);
}

TEST(EvidenceGate, StaleEvidenceIsRejected)
{
  auto gate = gateWithMap();
  verify(gate);
  const auto v = gate.verdict(kTfStamp + 2.0, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kStale);
  EXPECT_FALSE(v.verified);
}

TEST(EvidenceGate, OldEvidenceReadNowIsNotFresh)
{
  // 刚收到一份"采于两秒前"的证据：接收新鲜 ≠ 证据新鲜。
  auto gate = gateWithMap();
  for (int i = 0; i < 3; ++i) {
    gate.onEvidence(goodEvidence(kTfStamp, 8.0), kTfStamp);
  }
  const auto v = gate.verdict(kTfStamp, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kStale);
  EXPECT_FALSE(v.verified);
}

TEST(EvidenceGate, FutureStampIsRejected)
{
  auto gate = gateWithMap();
  for (int i = 0; i < 3; ++i) {
    gate.onEvidence(goodEvidence(kTfStamp, kTfStamp + 1.0), kTfStamp);
  }
  const auto v = gate.verdict(kTfStamp, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kTimestampInvalid);
  EXPECT_FALSE(v.verified);
}

TEST(EvidenceGate, WrongPriorMapIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample wrong = goodEvidence();
  wrong.prior_map_id = "lab-sample-pcd";
  for (int i = 0; i < 3; ++i) {
    wrong.sequence = nextSequence();
    gate.onEvidence(wrong, kTfStamp);
  }
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kMapMismatch);
  EXPECT_STREQ(v.reason, "PRIOR_MAP_MISMATCH");
  EXPECT_FALSE(v.verified) << "用错先验图会得到自洽但完全错误的位姿";
}

TEST(EvidenceGate, UnconfiguredMapIdNeverVerifies)
{
  // 没配置期望的先验图身份 = 不知道用的是哪张图 = 无法证明位姿对得上场地。
  RegistrationEvidenceGate gate;   // 不 setExpectedMapId
  for (int i = 0; i < 5; ++i) {
    gate.onEvidence(goodEvidence(), kTfStamp);
  }
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kMapMismatch);
  EXPECT_FALSE(v.verified);
}

TEST(EvidenceGate, NotConvergedIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.converged = false;
  gate.onEvidence(s, kTfStamp);
  EXPECT_EQ(gate.verdict(kTfStamp + 0.05, kTfStamp).status, EvidenceStatus::kNotConverged);
}

TEST(EvidenceGate, TooFewCorrespondencesIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.correspondences = 20;
  s.inliers = 20;
  gate.onEvidence(s, kTfStamp);
  EXPECT_EQ(
    gate.verdict(kTfStamp + 0.05, kTfStamp).status, EvidenceStatus::kTooFewCorrespondences);
}

TEST(EvidenceGate, LowInlierRatioIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.inliers = 300;      // 300/3000 = 0.1
  s.inlier_ratio = 0.1F;
  gate.onEvidence(s, kTfStamp);
  EXPECT_EQ(gate.verdict(kTfStamp + 0.05, kTfStamp).status, EvidenceStatus::kLowInlierRatio);
}

TEST(EvidenceGate, InlierRatioDerivedFromCountsWhenUnknown)
{
  // 比例漏填（NaN）不该直接判失败：计数是事实，可以自己算。
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.inlier_ratio = std::numeric_limits<float>::quiet_NaN();
  gate.onEvidence(s, kTfStamp);
  EXPECT_EQ(gate.verdict(kTfStamp + 0.05, kTfStamp).status, EvidenceStatus::kAcquiring)
    << "应能用 2700/3000 推导出合格比例";
}

// ---- A53-F01：协方差必须整体校验，不能只比几个对角元 ----

TEST(EvidenceGate, MissingCovarianceIsRejected)
{
  // 协方差缺失就**不能**证明未退化。不许把"不知道"当成"没有退化"。
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.pose_covariance.fill(nan());
  gate.onEvidence(s, kTfStamp);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kCovarianceUnknown);
  EXPECT_STREQ(v.reason, "COV_NOT_FINITE");
}

TEST(EvidenceGate, NegativeVarianceIsRejected)
{
  // 原来的漏洞：只判 `> 上限`，所以 -100 因为"没超过上限"而通过。
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.pose_covariance[0] = -100.0;
  s.pose_covariance[7] = -100.0;
  s.pose_covariance[14] = -100.0;
  gate.onEvidence(s, kTfStamp);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kCovarianceUnknown);
  EXPECT_STREQ(v.reason, "COV_NEGATIVE_VARIANCE");
  EXPECT_FALSE(v.verified) << "负方差不是'很小'，是非法";
}

TEST(EvidenceGate, NaNPositionVarianceIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.pose_covariance[7] = nan();
  gate.onEvidence(s, kTfStamp);
  EXPECT_EQ(
    gate.verdict(kTfStamp + 0.05, kTfStamp).status, EvidenceStatus::kCovarianceUnknown);
}

TEST(EvidenceGate, AsymmetricCovarianceIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.pose_covariance[0 * 6 + 1] = 1e-2;
  s.pose_covariance[1 * 6 + 0] = -1e-2;
  gate.onEvidence(s, kTfStamp);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kCovarianceUnknown);
  EXPECT_STREQ(v.reason, "COV_ASYMMETRIC");
}

TEST(EvidenceGate, NonPositiveSemidefiniteCovarianceIsRejected)
{
  // 对角元都合法、也对称，但强相关使矩阵非半正定。
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.pose_covariance[0 * 6 + 1] = 1e-3;
  s.pose_covariance[1 * 6 + 0] = 1e-3;
  gate.onEvidence(s, kTfStamp);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kCovarianceUnknown);
  EXPECT_STREQ(v.reason, "COV_NOT_PSD");
}

TEST(EvidenceGate, DegeneratePositionIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.pose_covariance[0] = 1.0;   // x 方向方差 1 m^2：这个方向上完全是猜的
  gate.onEvidence(s, kTfStamp);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kCovarianceUnknown);
  EXPECT_STREQ(v.reason, "COV_POSITION_VARIANCE_HIGH");
}

TEST(EvidenceGate, DegenerateYawIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.pose_covariance[35] = 1.0;   // yaw 方差 1 rad^2
  gate.onEvidence(s, kTfStamp);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kCovarianceUnknown);
  EXPECT_STREQ(v.reason, "COV_YAW_VARIANCE_HIGH");
}

TEST(EvidenceGate, DegenerateTiltIsRejected)
{
  // 地面机器人对倾斜敏感：横滚俯仰方差过大同样不能算可信。
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.pose_covariance[21] = 1.0;
  gate.onEvidence(s, kTfStamp);
  EXPECT_STREQ(
    gate.verdict(kTfStamp + 0.05, kTfStamp).reason, "COV_TILT_VARIANCE_HIGH");
}

// ---- A53-F02：内点统计必须自洽 ----

TEST(EvidenceGate, InlierRatioMustMatchCounts)
{
  // 消息声称 0.95，实际 200/3000 = 0.067。计数是事实，比例是可能填错的结论。
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.inliers = 200;
  s.inlier_ratio = 0.95F;
  gate.onEvidence(s, kTfStamp);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kInconsistentInlierRatio);
  EXPECT_STREQ(v.reason, "INLIER_RATIO_MISMATCH");
  EXPECT_FALSE(v.verified);
}

TEST(EvidenceGate, InliersExceedingCorrespondencesIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.correspondences = 3000;
  s.inliers = 5000;
  gate.onEvidence(s, kTfStamp);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kInconsistentCounts);
  EXPECT_STREQ(v.reason, "INCONSISTENT_INLIER_COUNTS");
}

TEST(EvidenceGate, RatioAboveOneIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.inlier_ratio = 1.5F;
  gate.onEvidence(s, kTfStamp);
  EXPECT_EQ(
    gate.verdict(kTfStamp + 0.05, kTfStamp).status,
    EvidenceStatus::kInconsistentInlierRatio);
}

TEST(EvidenceGate, RatioPassesButAbsoluteInliersTooFew)
{
  // 比例 95/300 = 0.317 达标，但绝对内点数不足，统计上仍然没有意义。
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.correspondences = 300;
  s.inliers = 95;
  s.inlier_ratio = 0.317F;
  gate.onEvidence(s, kTfStamp);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kTooFewInliers);
  EXPECT_STREQ(v.reason, "TOO_FEW_INLIERS");
}

// ---- A53-F03：同一条证据重发不得累加可信帧数 ----

TEST(EvidenceGate, DuplicateEvidenceDoesNotAccumulate)
{
  // 这就是漏洞本身：把同一条合格证据连发三次，不能等于"三次独立配准成功"。
  auto gate = gateWithMap();
  const EvidenceSample one = goodEvidence();
  for (int i = 0; i < gate.policy().good_frames_to_verify + 5; ++i) {
    gate.onEvidence(one, kTfStamp + 0.01 * i);
  }
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kDuplicateEvidence);
  EXPECT_FALSE(v.verified) << "重放同一条结果不能解锁可信";
  EXPECT_STREQ(v.reason, "REGISTRATION_EVIDENCE_DUPLICATE");
  EXPECT_EQ(v.consecutive_good, 1) << "只应记一次独立配准";
}

TEST(EvidenceGate, FrozenTimestampWithoutSequenceIsTreatedAsDuplicate)
{
  // 对方不提供序号时，采集时间完全没变只可能是重放/冻结。
  auto gate = gateWithMap();
  for (int i = 0; i < gate.policy().good_frames_to_verify + 2; ++i) {
    EvidenceSample s = goodEvidence();
    s.sequence = 0;          // 不提供序号
    gate.onEvidence(s, kTfStamp + 0.01 * i);
  }
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_FALSE(v.verified);
  EXPECT_EQ(v.status, EvidenceStatus::kDuplicateEvidence);
}

TEST(EvidenceGate, SequenceRegressionRestartsAcquisition)
{
  // 序号倒退 = 配准器重启或消息乱序：之前累积的连续可信属于另一条时间线。
  auto gate = gateWithMap();
  verify(gate);
  ASSERT_TRUE(gate.verdict(kTfStamp + 0.05, kTfStamp).verified);

  EvidenceSample restarted = goodEvidence();
  restarted.sequence = 1;    // 比之前小
  gate.onEvidence(restarted, kTfStamp + 0.06);
  const auto v = gate.verdict(kTfStamp + 0.07, kTfStamp);
  EXPECT_FALSE(v.verified) << "重启后必须重新累积";
  EXPECT_LT(v.consecutive_good, gate.policy().good_frames_to_verify);
}

TEST(EvidenceGate, StaleEvidenceClearsAccumulatedCounters)
{
  // 过期一次之后，不能靠恢复新鲜就立刻回到可信——必须重新累积。
  auto gate = gateWithMap();
  verify(gate);
  ASSERT_TRUE(gate.verdict(kTfStamp + 0.05, kTfStamp).verified);

  EXPECT_EQ(gate.verdict(kTfStamp + 5.0, kTfStamp).status, EvidenceStatus::kStale);
  const auto after = gate.verdict(kTfStamp + 0.1, kTfStamp);
  EXPECT_EQ(after.consecutive_good, 0) << "过期后连续可信计数必须清零";
  EXPECT_FALSE(after.verified);
}

TEST(EvidenceGate, MapChangeClearsAccumulatedCounters)
{
  auto gate = gateWithMap();
  verify(gate);
  ASSERT_TRUE(gate.verdict(kTfStamp + 0.05, kTfStamp).verified);

  gate.setExpectedMapId("field-2026-v4:sha256=deadbeef");
  const auto v = gate.verdict(kTfStamp + 0.06, kTfStamp);
  EXPECT_FALSE(v.verified) << "换图后旧图的连续可信不能沿用";
  EXPECT_EQ(v.consecutive_good, 0);
}

// ---- A53-F04：证据必须与 TF 严格绑定 ----

TEST(EvidenceGate, EvidenceMustBindToTheTfActuallyUsed)
{
  auto gate = gateWithMap();
  for (int i = 0; i < 3; ++i) {
    gate.onEvidence(goodEvidence(10.0), kTfStamp);
  }
  const auto v = gate.verdict(kTfStamp + 0.05, 10.5);   // 实际 TF 是 10.5
  EXPECT_EQ(v.status, EvidenceStatus::kTfMismatch);
  EXPECT_STREQ(v.reason, "EVIDENCE_TF_MISMATCH");
  EXPECT_FALSE(v.verified);
}

TEST(EvidenceGate, NoTfMeansEvidenceCannotVerify)
{
  auto gate = gateWithMap();
  verify(gate);
  const auto v = gate.verdict(kTfStamp + 0.05, nan());
  EXPECT_EQ(v.status, EvidenceStatus::kTfMismatch);
  EXPECT_FALSE(v.verified);
}

TEST(EvidenceGate, NaNTfStampCannotBypassBindingCheck)
{
  // `std::abs(NaN - x) > tol` 恒为 false。不先判有限性的话，
  // 这个比较会**静默通过**，绑定检查形同虚设。
  auto gate = gateWithMap();
  for (int i = 0; i < 3; ++i) {
    gate.onEvidence(goodEvidence(10.0), kTfStamp);
  }
  EvidenceSample s = goodEvidence();
  s.tf_source_stamp_s = nan();
  gate.onEvidence(s, kTfStamp + 0.02);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kTfMismatch);
  EXPECT_FALSE(v.verified) << "NaN 时间戳不得绕过绑定检查";
}

// ---- 其它 ----

TEST(EvidenceGate, InvalidSampleIsNotRecorded)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.source_stamp_s = nan();
  gate.onEvidence(s, kTfStamp);
  EXPECT_FALSE(gate.hasSample()) << "非法采样不写入，否则会污染新鲜度与连续计数";
}

TEST(EvidenceGate, ConsecutiveNotConvergedIsCounted)
{
  auto gate = gateWithMap([]{ EvidencePolicy p; p.max_consecutive_not_converged = 3;
      return p; }());
  for (int i = 0; i < 3; ++i) {
    EvidenceSample s = goodEvidence();
    s.converged = false;
    gate.onEvidence(s, kTfStamp);
  }
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.consecutive_not_converged, 3);
  EXPECT_FALSE(v.verified);
}

TEST(EvidenceGate, VerifiedVerdictCarriesRealUncertainty)
{
  // F07 的前提：证据成立时必须能给出真实不确定度，而不是恒 NaN。
  auto gate = gateWithMap();
  verify(gate);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  ASSERT_TRUE(v.verified);
  EXPECT_TRUE(v.covariance.valid);
  EXPECT_NEAR(v.covariance.position_std[0], 0.01, 1e-9);
  EXPECT_NEAR(v.covariance.yaw_std_rad, std::sqrt(1e-5), 1e-9);
}

TEST(EvidenceGate, StatusNamesAreStable)
{
  // 这些字符串会进 LocalizationHealth.reason，下游按它排查，不能悄悄改名。
  EXPECT_STREQ(
    nvwa::watchdog::evidenceStatusName(EvidenceStatus::kMissing),
    "REGISTRATION_EVIDENCE_MISSING");
  EXPECT_STREQ(
    nvwa::watchdog::evidenceStatusName(EvidenceStatus::kValid), "OK");
  EXPECT_STREQ(
    nvwa::watchdog::evidenceStatusName(EvidenceStatus::kStale),
    "REGISTRATION_EVIDENCE_STALE");
  EXPECT_STREQ(
    nvwa::watchdog::evidenceStatusName(EvidenceStatus::kDuplicateEvidence),
    "REGISTRATION_EVIDENCE_DUPLICATE");
  EXPECT_STREQ(
    nvwa::watchdog::evidenceStatusName(EvidenceStatus::kTfMismatch),
    "EVIDENCE_TF_MISMATCH");
}

// ---- registration_epoch：重启隔离 ----

TEST(EvidenceGate, EpochChangeResetsAccumulatedEvidence)
{
  // 配准器重启：序号从头计，但 epoch 变了，旧会话累积的连续可信不能继承。
  auto gate = gateWithMap();
  EvidenceSample first = goodEvidence();
  first.epoch = 1000;
  for (int i = 0; i < gate.policy().good_frames_to_verify; ++i) {
    EvidenceSample s = goodEvidence();
    s.epoch = 1000;
    gate.onEvidence(s, kTfStamp + 0.01 * i);
  }
  ASSERT_TRUE(gate.verdict(kTfStamp + 0.05, kTfStamp).verified);

  EvidenceSample restarted = goodEvidence();
  restarted.epoch = 2000;      // 新会话
  restarted.sequence = 1;      // 序号从头开始
  gate.onEvidence(restarted, kTfStamp + 0.06);
  const auto v = gate.verdict(kTfStamp + 0.07, kTfStamp);
  EXPECT_FALSE(v.verified) << "换会话后必须重新累积";
  EXPECT_EQ(v.status, EvidenceStatus::kEpochChanged);
  EXPECT_STREQ(v.reason, "REGISTRATION_EPOCH_CHANGED");
}

TEST(EvidenceGate, NewEpochSequenceIsNotTreatedAsRegression)
{
  // 新会话的序号从 1 开始是**合法**的，不能因为比旧序号小就判倒退。
  auto gate = gateWithMap();
  for (int i = 0; i < 5; ++i) {
    EvidenceSample s = goodEvidence();
    s.epoch = 1000;
    s.sequence = 100 + static_cast<std::uint64_t>(i);
    gate.onEvidence(s, kTfStamp);
  }
  EvidenceSample fresh = goodEvidence();
  fresh.epoch = 2000;
  fresh.sequence = 1;
  gate.onEvidence(fresh, kTfStamp + 0.02);
  EXPECT_NE(
    gate.verdict(kTfStamp + 0.05, kTfStamp).status,
    EvidenceStatus::kSequenceRegression);
}

TEST(EvidenceGate, SameEpochSequenceMustStillIncrease)
{
  // 会话不变时，序号必须严格递增；相同即重放。
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.epoch = 7;
  s.sequence = 42;
  gate.onEvidence(s, kTfStamp);
  gate.onEvidence(s, kTfStamp + 0.01);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kDuplicateEvidence);
  EXPECT_EQ(v.consecutive_good, 1);
}

TEST(EvidenceGate, MissingEpochFallsBackToSequenceOnly)
{
  // 发布端没提供 epoch（0）时退化为只按序号判重，不影响原有行为。
  auto gate = gateWithMap();
  verify(gate);
  EXPECT_TRUE(gate.verdict(kTfStamp + 0.05, kTfStamp).verified);
}
