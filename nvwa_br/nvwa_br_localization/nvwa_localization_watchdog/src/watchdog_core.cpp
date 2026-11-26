#include "nvwa_localization_watchdog/watchdog_core.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

namespace nvwa
{
namespace watchdog
{

namespace
{
constexpr double kRadToDeg = 180.0 / M_PI;

double yawOf(const Eigen::Isometry3d & T)
{
  return std::atan2(T.linear()(1, 0), T.linear()(0, 0));
}
}  // namespace

void WatchdogCore::reset(const WatchdogParams & params)
{
  params_ = params;
  report_ = WatchdogReport{};
  has_last_correction_ = false;
  last_correction_.setIdentity();
  last_correction_source_s_ = 0.0;
  last_correction_receipt_s_ = 0.0;
  drift_anchor_valid_ = false;
  drift_anchor_.setIdentity();
  static_frames_ = 0;
  identity_frames_ = 0;
  consecutive_bad_ = 0;
  period_window_.fill(0.0);
  period_count_ = 0;
  period_head_ = 0;
  // 证据门跟着一起清：控制权切换后必须重新拿到新证据，不能沿用旧的。
  const std::string map_id = evidence_.expectedMapId();
  evidence_.reset();
  evidence_.setExpectedMapId(map_id);
  report_.evidence_status = EvidenceStatus::kMissing;
  report_.evidence_verified = false;
}

void WatchdogCore::reset()
{
  reset(params_);
}

void WatchdogCore::pushPeriod(double period_s)
{
  const int window = std::clamp(params_.period_window, 1, static_cast<int>(kMaxPeriodWindow));
  period_window_[static_cast<std::size_t>(period_head_)] = period_s;
  period_head_ = (period_head_ + 1) % window;
  if (period_count_ < window) {
    ++period_count_;
  }
  recomputePeriodStats();
}

void WatchdogCore::recomputePeriodStats()
{
  // 只统计窗口内**有效**样本：环形缓冲里未写过的位置是 0，
  // 必须按 period_count_ 截断，否则均值会被一堆 0 拉低。
  const int n = period_count_;
  report_.period_samples = n;
  if (n == 0) {
    report_.mean_period_s = 0.0;
    report_.p95_period_s = 0.0;
    report_.max_period_s = 0.0;
    return;
  }

  std::array<double, kMaxPeriodWindow> sorted{};
  double sum = 0.0;
  double worst = 0.0;
  for (int i = 0; i < n; ++i) {
    const double value = period_window_[static_cast<std::size_t>(i)];
    sorted[static_cast<std::size_t>(i)] = value;
    sum += value;
    worst = std::max(worst, value);
  }
  report_.mean_period_s = sum / static_cast<double>(n);
  report_.max_period_s = worst;

  std::sort(sorted.begin(), sorted.begin() + n);
  // 最近秩法 P95：向上取整，n=30 时取第 29 个（index 28）。
  const int index = std::clamp(
    static_cast<int>(std::ceil(0.95 * static_cast<double>(n))) - 1, 0, n - 1);
  report_.p95_period_s = sorted[static_cast<std::size_t>(index)];
}

void WatchdogCore::onCorrection(
  const Eigen::Isometry3d & map_to_odom, double source_stamp_s, double receipt_s)
{
  if (!map_to_odom.matrix().allFinite() ||
    !std::isfinite(source_stamp_s) || !std::isfinite(receipt_s))
  {
    return;
  }

  report_.has_tf = true;
  report_.tf_stale = false;
  report_.tf_age_s = 0.0;
  report_.tf_receipt_age_s = 0.0;
  report_.last_correction_m = 0.0;
  report_.last_correction_yaw_deg = 0.0;

  if (has_last_correction_) {
    // 周期用**源时间戳**算：这是 TF_UPDATE_PERIOD（发布节奏）。
    // 它不是 GICP 的计算耗时——后者只在配准器内部，外部无法推算。
    const double period = source_stamp_s - last_correction_source_s_;
    if (period > 0.0) {
      pushPeriod(period);
    }

    // 修正量的变化量 = 这一帧相对上一帧的"跳"
    const Eigen::Isometry3d delta = last_correction_.inverse() * map_to_odom;
    const double d_trans = delta.translation().norm();
    double d_yaw = yawOf(map_to_odom) - yawOf(last_correction_);
    while (d_yaw > M_PI) {
      d_yaw -= 2.0 * M_PI;
    }
    while (d_yaw < -M_PI) {
      d_yaw += 2.0 * M_PI;
    }
    const double d_yaw_deg = std::abs(d_yaw) * kRadToDeg;

    report_.last_correction_m = d_trans;
    report_.last_correction_yaw_deg = d_yaw_deg;

    if (d_trans > params_.max_correction_m || d_yaw_deg > params_.max_correction_yaw_deg) {
      ++report_.jump_count;
      ++consecutive_bad_;
      // 突跳：冻结漂移基准，不让它污染累积漂移统计
      drift_anchor_valid_ = false;
    } else {
      // 这一次配准看起来正常：连续计数清零。
      consecutive_bad_ = 0;
    }
    report_.consecutive_bad = consecutive_bad_;
  }

  // 静止期间的缓慢漂移：锚点固定在进入静止后第一帧的修正量。
  // 这段必须在 has_last_correction_ 之外——进静止后的第一帧就要立锚点，
  // 否则要等到第二帧才立、第三帧才能测出漂移，白白漏掉一帧。
  if (report_.stationary) {
    if (!drift_anchor_valid_) {
      drift_anchor_ = map_to_odom;
      drift_anchor_valid_ = true;
      report_.static_drift_m = 0.0;
    } else {
      report_.static_drift_m = (map_to_odom.translation() - drift_anchor_.translation()).norm();
    }
  }

  // "没有全局修正"的指纹：map->odom 恰好是单位变换（init_pose 直发）。
  //
  // **只作诊断**。单位阵既可能是"配准成功且恰在初始位姿"，也可能是"从未配准"，
  // 无法区分，所以它不能决定健康状态（A-05.1）。
  constexpr double kIdentityEpsM = 1e-9;
  constexpr double kIdentityEpsRad = 1e-12;
  const bool identity = map_to_odom.translation().norm() < kIdentityEpsM &&
    std::abs(yawOf(map_to_odom)) < kIdentityEpsRad;
  identity_frames_ = identity ? identity_frames_ + 1 : 0;
  report_.identity_frames = identity_frames_;

  last_correction_ = map_to_odom;
  last_correction_source_s_ = source_stamp_s;
  last_correction_receipt_s_ = receipt_s;
  has_last_correction_ = true;
  ++report_.updates;

  refresh(receipt_s);
}

void WatchdogCore::onCorrection(const Eigen::Isometry3d & map_to_odom, double now_s)
{
  // 离线回放/单测：源时间戳与接收时间相同。
  onCorrection(map_to_odom, now_s, now_s);
}

void WatchdogCore::setPriorMapId(std::string map_id)
{
  evidence_.setExpectedMapId(std::move(map_id));
}

void WatchdogCore::onRegistrationEvidence(const EvidenceSample & sample, double receipt_s)
{
  evidence_.onEvidence(sample, receipt_s);
}

void WatchdogCore::onVelocity(double linear_speed, double now_s)
{
  if (!std::isfinite(linear_speed)) {
    static_frames_ = 0;
  } else if (std::abs(linear_speed) < params_.static_linear_eps) {
    ++static_frames_;
  } else {
    static_frames_ = 0;
    drift_anchor_valid_ = false;
    report_.static_drift_m = 0.0;
  }

  const bool was_stationary = report_.stationary;
  report_.stationary = static_frames_ >= params_.static_frames;
  if (report_.stationary && !was_stationary) {
    // 刚进入静止：立锚点
    drift_anchor_valid_ = false;
    report_.static_drift_m = 0.0;
  }
  if (!report_.stationary) {
    report_.static_drift_m = 0.0;
  }
  refresh(now_s);
}

void WatchdogCore::tick(double now_s)
{
  refresh(now_s);
}

void WatchdogCore::refresh(double now_s)
{
  if (!has_last_correction_) {
    report_.state = 0;
    report_.reason = "NO_DATA";
    return;
  }

  // 陈旧判定用**源时间戳**：一份挂了两分钟的旧 TF，不会因为我们刚读到它就变新鲜。
  report_.tf_age_s = std::max(0.0, now_s - last_correction_source_s_);
  report_.tf_receipt_age_s = std::max(0.0, now_s - last_correction_receipt_s_);
  report_.tf_stale = report_.tf_age_s > params_.tf_timeout_s;

  if (report_.tf_stale) {
    report_.state = 4;  // LOST：全局定位没有输出了
    report_.reason = "MAP_ODOM_STALE";
    return;
  }
  // 没有先验点云：不存在全局定位，绝不能报 TRACKING。
  if (!params_.prior_map_available) {
    report_.state = 0;  // UNINITIALIZED
    report_.reason = "PRIOR_MAP_MISSING";
    return;
  }
  // 连续错误配准：单次突跳可能只是重定位收敛，**连续**突跳就是配准在锁错。
  // 这一条比单次突跳更硬——直接 LOST，不给"再试一次"的机会。
  if (consecutive_bad_ >= std::max(1, params_.max_consecutive_bad_corrections)) {
    report_.state = 4;  // LOST
    report_.reason = "CONSECUTIVE_BAD_CORRECTIONS";
    return;
  }
  if (report_.static_drift_m > params_.static_drift_limit_m) {
    report_.state = 3;  // DEGRADED：车没动但修正在涨
    report_.reason = "STATIC_DRIFT";
    return;
  }
  if (report_.jump_count > 0 && report_.last_correction_m > params_.max_correction_m) {
    report_.state = 3;
    report_.reason = "CORRECTION_JUMP";
    return;
  }
  // 配准太慢：GICP 跟不上，但 map->odom 还在更新（真断了会是 MAP_ODOM_STALE）。
  // 这时候定位"还在"，只是越来越旧——必须降级，不能报 TRACKING。
  if (report_.mean_period_s > params_.registration_period_degraded_s &&
    period_count_ >= std::max(1, params_.min_period_samples))
  {
    report_.state = 3;  // DEGRADED
    report_.reason = "REGISTRATION_SLOW";
    return;
  }
  // 配准证据：外围指标全绿只说明"没发现异常"，不说明"配准成功"。
  // 只有真实证据（收敛 + 有效对应点 + 未退化 + 先验图匹配 + 绑定同一 TF）
  // 才允许声明 GLOBAL_TRACKING。
  //
  // 这里**没有**任何人工开关：`verified` 只能由连续合格的真实采样产生。
  const EvidenceVerdict evidence = evidence_.verdict(now_s, last_correction_source_s_);
  report_.evidence_status = evidence.status;
  report_.evidence_verified = evidence.verified;
  if (!evidence.verified) {
    report_.state = 3;  // DEGRADED
    report_.reason = evidence.reason;
    return;
  }
  report_.state = 2;  // GLOBAL_TRACKING
  report_.reason = "OK";
}

}  // namespace watchdog
}  // namespace nvwa
