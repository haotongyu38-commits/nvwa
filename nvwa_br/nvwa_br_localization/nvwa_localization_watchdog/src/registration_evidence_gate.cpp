#include "nvwa_localization_watchdog/registration_evidence_gate.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa
{
namespace watchdog
{

const char * evidenceStatusName(EvidenceStatus status)
{
  switch (status) {
    case EvidenceStatus::kMissing: return "REGISTRATION_EVIDENCE_MISSING";
    case EvidenceStatus::kTimestampInvalid: return "REGISTRATION_EVIDENCE_TIMESTAMP_INVALID";
    case EvidenceStatus::kStale: return "REGISTRATION_EVIDENCE_STALE";
    case EvidenceStatus::kMapMismatch: return "PRIOR_MAP_MISMATCH";
    case EvidenceStatus::kNotConverged: return "REGISTRATION_NOT_CONVERGED";
    case EvidenceStatus::kLowInlierRatio: return "LOW_INLIER_RATIO";
    case EvidenceStatus::kTooFewCorrespondences: return "TOO_FEW_CORRESPONDENCES";
    case EvidenceStatus::kCovarianceUnknown: return "POSE_COVARIANCE_UNKNOWN";
    case EvidenceStatus::kPositionDegenerate: return "POSITION_DEGENERATE";
    case EvidenceStatus::kYawDegenerate: return "YAW_DEGENERATE";
    case EvidenceStatus::kTfMismatch: return "EVIDENCE_TF_MISMATCH";
    case EvidenceStatus::kAcquiring: return "REGISTRATION_ACQUIRING";
    case EvidenceStatus::kValid: return "OK";
  }
  return "REGISTRATION_UNVERIFIED";
}

namespace
{
// 6x6 行优先：(x, y, z, roll, pitch, yaw)
constexpr std::size_t kVarX = 0 * 6 + 0;
constexpr std::size_t kVarY = 1 * 6 + 1;
constexpr std::size_t kVarZ = 2 * 6 + 2;
constexpr std::size_t kVarYaw = 5 * 6 + 5;

bool finiteRatio(const EvidenceSample & sample, double & out)
{
  // 优先用对方给的比例；为 NaN 就自己从计数推——计数是事实，比例可能是漏填。
  if (std::isfinite(sample.inlier_ratio)) {
    out = sample.inlier_ratio;
    return true;
  }
  if (sample.correspondences == 0) {
    return false;
  }
  out = static_cast<double>(sample.inliers) / static_cast<double>(sample.correspondences);
  return true;
}
}  // namespace

void RegistrationEvidenceGate::reset(const EvidencePolicy & policy)
{
  policy_ = policy;
  expected_map_id_.clear();
  has_sample_ = false;
  last_sample_ = EvidenceSample{};
  last_receipt_s_ = 0.0;
  consecutive_good_ = 0;
  consecutive_not_converged_ = 0;
}

void RegistrationEvidenceGate::reset()
{
  reset(policy_);
}

void RegistrationEvidenceGate::setExpectedMapId(std::string map_id)
{
  expected_map_id_ = std::move(map_id);
}

EvidenceVerdict RegistrationEvidenceGate::classify(const EvidenceSample & sample) const
{
  EvidenceVerdict out;

  // 先验图身份：不知道用的哪张图，就无法证明位姿对得上真实场地。
  // 空 expected 也算不匹配——"没配置"不等于"随便哪张都行"。
  if (expected_map_id_.empty() || sample.prior_map_id != expected_map_id_) {
    out.status = EvidenceStatus::kMapMismatch;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  if (!sample.converged) {
    out.status = EvidenceStatus::kNotConverged;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  if (sample.correspondences < policy_.min_correspondences) {
    out.status = EvidenceStatus::kTooFewCorrespondences;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  double ratio = 0.0;
  if (!finiteRatio(sample, ratio) || ratio < policy_.min_inlier_ratio) {
    out.status = EvidenceStatus::kLowInlierRatio;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  // 协方差缺失就**不能**证明未退化。不许把"不知道"当成"没有退化"。
  if (!sample.has_covariance) {
    out.status = EvidenceStatus::kCovarianceUnknown;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  const double var_x = sample.pose_covariance[kVarX];
  const double var_y = sample.pose_covariance[kVarY];
  const double var_z = sample.pose_covariance[kVarZ];
  const double var_yaw = sample.pose_covariance[kVarYaw];
  if (!std::isfinite(var_x) || !std::isfinite(var_y) || !std::isfinite(var_z)) {
    out.status = EvidenceStatus::kCovarianceUnknown;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  if (var_x > policy_.max_position_var_m2 || var_y > policy_.max_position_var_m2 ||
    var_z > policy_.max_position_var_m2)
  {
    out.status = EvidenceStatus::kPositionDegenerate;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  if (!std::isfinite(var_yaw) || var_yaw > policy_.max_yaw_var_rad2) {
    out.status = EvidenceStatus::kYawDegenerate;
    out.reason = evidenceStatusName(out.status);
    return out;
  }

  out.status = EvidenceStatus::kValid;
  out.reason = "OK";
  return out;
}

void RegistrationEvidenceGate::onEvidence(const EvidenceSample & sample, double receipt_s)
{
  if (!std::isfinite(receipt_s) || !std::isfinite(sample.source_stamp_s)) {
    // 非法采样不写入：写进去会污染"新鲜度"与连续计数。
    return;
  }

  last_sample_ = sample;
  last_receipt_s_ = receipt_s;
  has_sample_ = true;

  const EvidenceVerdict v = classify(sample);
  if (v.status == EvidenceStatus::kValid) {
    ++consecutive_good_;
    consecutive_not_converged_ = 0;
  } else {
    // 任何一次不合格立刻撤销：不靠"等它自己好"。
    consecutive_good_ = 0;
    if (v.status == EvidenceStatus::kNotConverged) {
      ++consecutive_not_converged_;
    } else {
      consecutive_not_converged_ = 0;
    }
  }
}

EvidenceVerdict RegistrationEvidenceGate::verdict(
  double now_s, double current_tf_stamp_s) const
{
  EvidenceVerdict out;
  out.consecutive_good = consecutive_good_;
  out.consecutive_not_converged = consecutive_not_converged_;

  if (!has_sample_) {
    out.status = EvidenceStatus::kMissing;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  if (!std::isfinite(now_s) || !std::isfinite(last_sample_.source_stamp_s)) {
    out.status = EvidenceStatus::kTimestampInvalid;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  // 采集时间超前：会让 age 变负，过期判定永远不成立。
  if (last_sample_.source_stamp_s > now_s + std::max(policy_.max_future_skew_s, 0.0)) {
    out.status = EvidenceStatus::kTimestampInvalid;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  // 过期按**采集时间**算：刚收到但采于两秒前的证据是旧的。
  if (now_s - last_sample_.source_stamp_s > policy_.max_age_s) {
    out.status = EvidenceStatus::kStale;
    out.reason = evidenceStatusName(out.status);
    return out;
  }

  const EvidenceVerdict content = classify(last_sample_);
  if (content.status != EvidenceStatus::kValid) {
    out.status = content.status;
    out.reason = content.reason;
    return out;
  }
  if (consecutive_not_converged_ >= std::max(1, policy_.max_consecutive_not_converged)) {
    out.status = EvidenceStatus::kNotConverged;
    out.reason = evidenceStatusName(out.status);
    return out;
  }

  // 证据必须绑定到我们实际使用的那一条 map->odom。
  // 否则"证据说这次配准很好"和"位姿来自哪一帧"可能是两回事。
  if (!std::isfinite(current_tf_stamp_s)) {
    out.status = EvidenceStatus::kTfMismatch;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  if (std::abs(last_sample_.tf_source_stamp_s - current_tf_stamp_s) >
    policy_.max_tf_binding_skew_s)
  {
    out.status = EvidenceStatus::kTfMismatch;
    out.reason = evidenceStatusName(out.status);
    return out;
  }

  if (consecutive_good_ < std::max(1, policy_.good_frames_to_verify)) {
    out.status = EvidenceStatus::kAcquiring;
    out.reason = evidenceStatusName(out.status);
    return out;
  }

  out.status = EvidenceStatus::kValid;
  out.reason = "OK";
  out.verified = true;
  return out;
}

}  // namespace watchdog
}  // namespace nvwa
