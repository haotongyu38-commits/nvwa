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
    case EvidenceStatus::kTooFewCorrespondences: return "TOO_FEW_CORRESPONDENCES";
    case EvidenceStatus::kInconsistentCounts: return "INCONSISTENT_INLIER_COUNTS";
    case EvidenceStatus::kTooFewInliers: return "TOO_FEW_INLIERS";
    case EvidenceStatus::kInconsistentInlierRatio: return "INLIER_RATIO_MISMATCH";
    case EvidenceStatus::kLowInlierRatio: return "LOW_INLIER_RATIO";
    case EvidenceStatus::kCovarianceUnknown: return "POSE_COVARIANCE_UNKNOWN";
    case EvidenceStatus::kDuplicateEvidence: return "REGISTRATION_EVIDENCE_DUPLICATE";
    case EvidenceStatus::kSequenceRegression: return "REGISTRATION_SEQUENCE_REGRESSION";
    case EvidenceStatus::kEpochChanged: return "REGISTRATION_EPOCH_CHANGED";
    case EvidenceStatus::kTfMismatch: return "EVIDENCE_TF_MISMATCH";
    case EvidenceStatus::kAcquiring: return "REGISTRATION_ACQUIRING";
    case EvidenceStatus::kValid: return "OK";
  }
  return "REGISTRATION_UNVERIFIED";
}

void RegistrationEvidenceGate::clearCounters()
{
  consecutive_good_ = 0;
}

void RegistrationEvidenceGate::reset(const EvidencePolicy & policy)
{
  policy_ = policy;
  expected_map_id_.clear();
  has_sample_ = false;
  last_sample_ = EvidenceSample{};
  last_receipt_s_ = 0.0;
  consecutive_good_ = 0;
  consecutive_not_converged_ = 0;
  has_sequence_ = false;
  last_sequence_ = 0;
  has_epoch_ = false;
  last_epoch_ = 0;
  last_epoch_changed_ = false;
  has_accepted_stamp_ = false;
  last_accepted_source_stamp_ = 0.0;
  last_was_duplicate_ = false;
}

void RegistrationEvidenceGate::reset()
{
  reset(policy_);
}

void RegistrationEvidenceGate::setExpectedMapId(std::string map_id)
{
  if (map_id != expected_map_id_) {
    // 换图意味着之前的连续可信是**基于另一张图**得到的，必须重新累积。
    clearCounters();
  }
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
  // 内点数不可能多于对应点数。反过来说明发布端把字段搞混了，
  // 此时"比例"这个东西已经不可解释，不能继续往下算。
  if (sample.inliers > sample.correspondences) {
    out.status = EvidenceStatus::kInconsistentCounts;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  if (sample.inliers < policy_.min_inliers) {
    out.status = EvidenceStatus::kTooFewInliers;
    out.reason = evidenceStatusName(out.status);
    return out;
  }

  // 比例**自己算**，不采信消息里的字段。
  // 曾经优先相信消息给的 inlier_ratio：1000 个对应点里只有 1 个内点、
  // 却声称 ratio=0.95，照样能过。计数是事实，比例是可能填错的结论。
  const double computed_ratio =
    static_cast<double>(sample.inliers) / static_cast<double>(sample.correspondences);
  if (std::isfinite(sample.inlier_ratio) &&
    std::abs(static_cast<double>(sample.inlier_ratio) - computed_ratio) >
    policy_.max_ratio_inconsistency)
  {
    out.status = EvidenceStatus::kInconsistentInlierRatio;
    out.reason = evidenceStatusName(out.status);
    return out;
  }
  if (computed_ratio < policy_.min_inlier_ratio) {
    out.status = EvidenceStatus::kLowInlierRatio;
    out.reason = evidenceStatusName(out.status);
    return out;
  }

  // 协方差的合法性交给数学库，这里不重复实现。
  const auto cov = nvwa::registration::validateRosCovariance(
    sample.pose_covariance, policy_.covariance);
  out.covariance = cov;
  if (!cov.valid) {
    out.status = EvidenceStatus::kCovarianceUnknown;
    // 用数学库给出的具体原因（COV_NEGATIVE_VARIANCE / COV_NOT_PSD / ...），
    // 比笼统的 POSE_COVARIANCE_UNKNOWN 更能定位问题。
    out.reason = cov.reason;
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

  // ---- 会话身份：重启隔离 ----
  //
  // 序号单独用不够。进程重启后序号从头计，消费端只比大小的话，
  // 重启后的 seq=1 要么被判"倒退"，要么——如果上一进程的证据还没过期——
  // 让上一进程的证据被当成当前证据。epoch 把两个生命周期明确分开。
  bool epoch_changed = false;
  if (sample.epoch != 0) {
    if (has_epoch_ && sample.epoch != last_epoch_) {
      epoch_changed = true;
    }
    has_epoch_ = true;
    last_epoch_ = sample.epoch;
  }
  last_epoch_changed_ = epoch_changed;
  if (epoch_changed) {
    clearCounters();
    consecutive_not_converged_ = 0;
    // 新会话的序号从任何值开始都合法，不能按"倒退"处理。
    has_sequence_ = false;
  }

  // ---- 防重放 ----
  bool duplicate = false;
  bool regression = false;
  if (sample.sequence != 0) {
    if (has_sequence_) {
      if (sample.sequence == last_sequence_) {
        duplicate = true;
      } else if (sample.sequence < last_sequence_) {
        regression = true;
      }
    }
  } else if (has_accepted_stamp_) {
    // 对方没有提供序号时，退化为"采集时间完全没变就当成同一条结果"。
    // 真实配准每次都会用新的点云，同一时间戳重复出现只可能是重放或冻结。
    if (sample.source_stamp_s == last_accepted_source_stamp_) {
      duplicate = true;
    }
  }

  last_sample_ = sample;
  last_receipt_s_ = receipt_s;
  has_sample_ = true;
  last_was_duplicate_ = duplicate;

  if (regression) {
    // 序号倒退 = 配准器重启或消息乱序。之前的连续计数属于另一条时间线，
    // 不能继承。
    clearCounters();
    consecutive_not_converged_ = 0;
    last_was_duplicate_ = false;
    has_sequence_ = true;
    last_sequence_ = sample.sequence;
    if (sample.sequence == 0) {
      has_sequence_ = false;
    }
    has_accepted_stamp_ = true;
    last_accepted_source_stamp_ = sample.source_stamp_s;
    return;
  }
  if (duplicate) {
    // 重复不计为新的一次成功，但**也不重置**计数器——
    // 否则"重发三次"会变成"三次都从头开始"，仍然能骗过滞回。
    return;
  }

  if (sample.sequence != 0) {
    has_sequence_ = true;
    last_sequence_ = sample.sequence;
  }
  has_accepted_stamp_ = true;
  last_accepted_source_stamp_ = sample.source_stamp_s;

  const EvidenceVerdict v = classify(sample);
  if (v.status == EvidenceStatus::kValid) {
    ++consecutive_good_;
    consecutive_not_converged_ = 0;
  } else {
    clearCounters();
    if (v.status == EvidenceStatus::kNotConverged) {
      ++consecutive_not_converged_;
    } else {
      consecutive_not_converged_ = 0;
    }
  }
}

EvidenceVerdict RegistrationEvidenceGate::verdict(
  double now_s, double current_tf_stamp_s)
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
    clearCounters();
    return out;
  }
  // 采集时间超前：会让 age 变负，过期判定永远不成立。
  if (last_sample_.source_stamp_s > now_s + std::max(policy_.max_future_skew_s, 0.0)) {
    out.status = EvidenceStatus::kTimestampInvalid;
    out.reason = evidenceStatusName(out.status);
    clearCounters();
    return out;
  }
  // 过期按**采集时间**算：刚收到但采于两秒前的证据是旧的。
  if (now_s - last_sample_.source_stamp_s > policy_.max_age_s) {
    out.status = EvidenceStatus::kStale;
    out.reason = evidenceStatusName(out.status);
    clearCounters();
    return out;
  }

  const EvidenceVerdict content = classify(last_sample_);
  out.covariance = content.covariance;
  if (content.status != EvidenceStatus::kValid) {
    out.status = content.status;
    out.reason = content.reason;
    clearCounters();
    return out;
  }

  if (last_epoch_changed_) {
    // 会话切换后，这条新证据本身可能合格，但"连续可信"已经被清空，
    // 不能凭它直接恢复可信等级。显式报出来，避免被误读成普通 ACQUIRING。
    out.status = EvidenceStatus::kEpochChanged;
    out.reason = evidenceStatusName(out.status);
    return out;
  }

  if (last_was_duplicate_) {
    // 内容合格，但这是同一条结果的重发：它不能算作新的独立配准，
    // 因此既不能提升可信等级，也不能利用它维持旧的可信等级。
    out.status = EvidenceStatus::kDuplicateEvidence;
    out.reason = evidenceStatusName(out.status);
    return out;
  }

  if (consecutive_not_converged_ >= std::max(1, policy_.max_consecutive_not_converged)) {
    out.status = EvidenceStatus::kNotConverged;
    out.reason = evidenceStatusName(out.status);
    clearCounters();
    return out;
  }

  // 证据必须绑定到我们实际使用的那一条 map->odom。
  // 两个时间戳都要显式查有限性：`abs(NaN - x) > tol` 恒为 false，
  // 不先判 NaN 的话这个比较会**静默通过**，绑定检查形同虚设。
  if (!std::isfinite(current_tf_stamp_s) ||
    !std::isfinite(last_sample_.tf_source_stamp_s))
  {
    out.status = EvidenceStatus::kTfMismatch;
    out.reason = evidenceStatusName(out.status);
    clearCounters();
    return out;
  }
  if (std::abs(last_sample_.tf_source_stamp_s - current_tf_stamp_s) >
    policy_.max_tf_binding_skew_s)
  {
    out.status = EvidenceStatus::kTfMismatch;
    out.reason = evidenceStatusName(out.status);
    clearCounters();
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
  out.consecutive_good = consecutive_good_;
  return out;
}

}  // namespace watchdog
}  // namespace nvwa
