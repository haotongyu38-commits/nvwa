#include "nvwa_localization_watchdog/watchdog_core.hpp"

#include <cmath>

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
  last_correction_time_s_ = 0.0;
  drift_anchor_valid_ = false;
  drift_anchor_.setIdentity();
  static_frames_ = 0;
  identity_frames_ = 0;
  consecutive_bad_ = 0;
  period_min_s_ = 0.0;
  period_max_s_ = 0.0;
  period_sum_s_ = 0.0;
  period_count_ = 0;
}

void WatchdogCore::reset()
{
  reset(params_);
}

void WatchdogCore::onCorrection(const Eigen::Isometry3d & map_to_odom, double now_s)
{
  if (!map_to_odom.matrix().allFinite() || !std::isfinite(now_s)) {
    return;
  }

  report_.has_tf = true;
  report_.tf_stale = false;
  report_.tf_age_s = 0.0;
  report_.last_correction_m = 0.0;
  report_.last_correction_yaw_deg = 0.0;

  if (has_last_correction_) {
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

    // 周期统计：真实配准的耗时随点云/收敛情况波动，定时器空转则几乎恒定。
    // 只作诊断量输出，**不**参与状态判定（判定需要真实配准信息，见 A05 文档）。
    const double period = now_s - last_correction_time_s_;
    if (period > 0.0) {
      period_min_s_ = (period_count_ == 0) ? period : std::min(period_min_s_, period);
      period_max_s_ = (period_count_ == 0) ? period : std::max(period_max_s_, period);
      period_sum_s_ += period;
      ++period_count_;
      report_.mean_period_s = period_sum_s_ / static_cast<double>(period_count_);
      report_.period_jitter_s = period_max_s_ - period_min_s_;
    }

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
  // 注意判的是**变换本身**，不是"它变了多少"——否则零速时也会误判。
  constexpr double kIdentityEpsM = 1e-9;
  constexpr double kIdentityEpsRad = 1e-12;
  const bool identity = map_to_odom.translation().norm() < kIdentityEpsM &&
                        std::abs(yawOf(map_to_odom)) < kIdentityEpsRad;
  identity_frames_ = identity ? identity_frames_ + 1 : 0;
  report_.identity_frames = identity_frames_;

  last_correction_ = map_to_odom;
  last_correction_time_s_ = now_s;
  has_last_correction_ = true;
  ++report_.updates;

  refresh(now_s);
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

  report_.tf_age_s = std::max(0.0, now_s - last_correction_time_s_);
  report_.tf_stale = report_.tf_age_s > params_.tf_timeout_s;

  if (report_.tf_stale) {
    report_.state = 4;  // LOST：全局定位没有输出了
    report_.reason = "MAP_ODOM_STALE";
    return;
  }
  // 没有先验点云：不存在全局定位，绝不能报 TRACKING。
  // 这是"初始 map->odom 不等于重定位成功"的硬约束。
  if (!params_.prior_map_available) {
    report_.state = 0;  // UNINITIALIZED
    report_.reason = "PRIOR_MAP_MISSING";
    return;
  }
  // TF 在更新但修正量恒为单位阵：只发布了初始位姿，没有真正配准。
  if (identity_frames_ >= params_.identity_correction_frames) {
    report_.state = 1;  // ODOM_ONLY
    report_.reason = "NO_GLOBAL_CORRECTION";
    return;
  }
  if (report_.static_drift_m > params_.static_drift_limit_m) {
    report_.state = 3;  // DEGRADED：车没动但修正在涨
    report_.reason = "STATIC_DRIFT";
    return;
  }
  // 连续错误配准：单次突跳可能只是重定位收敛，**连续**突跳就是配准在锁错。
  // 这一条比单次突跳更硬——直接 LOST，不给"再试一次"的机会。
  if (consecutive_bad_ >= std::max(1, params_.max_consecutive_bad_corrections)) {
    report_.state = 4;  // LOST
    report_.reason = "CONSECUTIVE_BAD_CORRECTIONS";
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
    period_count_ >= static_cast<std::uint64_t>(std::max(1, params_.min_period_samples)))
  {
    report_.state = 3;  // DEGRADED
    report_.reason = "REGISTRATION_SLOW";
    return;
  }
  report_.state = 2;  // GLOBAL_TRACKING
  report_.reason = "OK";
}

}  // namespace watchdog
}  // namespace nvwa
