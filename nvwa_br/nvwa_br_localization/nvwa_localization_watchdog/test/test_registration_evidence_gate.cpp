// 配准证据门的回归测试（A53-01）。
//
// 守的核心命题：**只有真实证据能解锁可信，没有任何人工开关可以替代。**
// 下面每一条都对应一种"看起来没问题、其实没证据"的情形。
#include <gtest/gtest.h>

#include <cmath>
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

EvidenceSample goodEvidence(double tf_stamp_s = kTfStamp, double source_stamp_s = kTfStamp)
{
  EvidenceSample s;
  s.converged = true;
  s.iterations = 30;
  s.fitness_score = 0.02F;
  s.processing_time_ms = 45.0F;
  s.correspondences = 3000;
  s.inliers = 2700;
  s.inlier_ratio = 0.9F;
  s.source_points = 40000;
  s.target_points = 120000;
  s.has_covariance = true;
  s.pose_covariance.fill(0.0);
  s.pose_covariance[0] = 1e-4;    // x
  s.pose_covariance[7] = 1e-4;    // y
  s.pose_covariance[14] = 1e-4;   // z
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
  // 采集时间停在 10.0，而现在是 12.0：证据本身是旧的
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
  // 采集时间比 now 超前 1 秒：age 会变负，过期判定永远不成立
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

TEST(EvidenceGate, MissingCovarianceIsRejected)
{
  // 协方差缺失就**不能**证明未退化。不许把"不知道"当成"没有退化"。
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.has_covariance = false;
  s.pose_covariance.fill(nan());
  gate.onEvidence(s, kTfStamp);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kCovarianceUnknown);
  EXPECT_STREQ(v.reason, "POSE_COVARIANCE_UNKNOWN");
}

TEST(EvidenceGate, NaNPositionVarianceIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.pose_covariance[7] = nan();
  gate.onEvidence(s, kTfStamp);
  EXPECT_EQ(gate.verdict(kTfStamp + 0.05, kTfStamp).status, EvidenceStatus::kCovarianceUnknown);
}

TEST(EvidenceGate, DegeneratePositionIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.pose_covariance[0] = 1.0;   // x 方向方差 1 m^2：这个方向上完全是猜的
  gate.onEvidence(s, kTfStamp);
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.status, EvidenceStatus::kPositionDegenerate);
  EXPECT_STREQ(v.reason, "POSITION_DEGENERATE");
}

TEST(EvidenceGate, DegenerateYawIsRejected)
{
  auto gate = gateWithMap();
  EvidenceSample s = goodEvidence();
  s.pose_covariance[35] = 1.0;   // yaw 方差 1 rad^2
  gate.onEvidence(s, kTfStamp);
  EXPECT_EQ(gate.verdict(kTfStamp + 0.05, kTfStamp).status, EvidenceStatus::kYawDegenerate);
}

TEST(EvidenceGate, EvidenceMustBindToTheTfActuallyUsed)
{
  // 证据说"这次配准很好"，但当前用的 map->odom 是另一帧 —— 两回事。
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
  EvidenceSample s = goodEvidence();
  s.converged = false;
  for (int i = 0; i < 3; ++i) {
    gate.onEvidence(s, kTfStamp);
  }
  const auto v = gate.verdict(kTfStamp + 0.05, kTfStamp);
  EXPECT_EQ(v.consecutive_not_converged, 3);
  EXPECT_FALSE(v.verified);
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
}
