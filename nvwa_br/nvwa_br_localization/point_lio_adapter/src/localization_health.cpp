#include "point_lio_adapter/localization_health.hpp"

#include <algorithm>
#include <cmath>

namespace nvwa
{
namespace localization
{

namespace
{
constexpr double kRadToDeg = 180.0 / M_PI;

double yawOf(const Eigen::Isometry3d & T)
{
  return std::atan2(T.linear()(1, 0), T.linear()(0, 0));
}

/// 两个位姿之间的平移与偏航差（度）
void poseDelta(
  const Eigen::Isometry3d & a, const Eigen::Isometry3d & b,
  double * trans_m, double * yaw_deg)
{
  *trans_m = (b.translation() - a.translation()).norm();
  double dyaw = yawOf(b) - yawOf(a);
  while (dyaw > M_PI) {
    dyaw -= 2.0 * M_PI;
  }
  while (dyaw < -M_PI) {
    dyaw += 2.0 * M_PI;
  }
  *yaw_deg = std::abs(dyaw) * kRadToDeg;
}
}  // namespace

const char * toString(HealthState state)
{
  switch (state) {
    case HealthState::UNINITIALIZED: return "UNINITIALIZED";
    case HealthState::ODOM_ONLY: return "ODOM_ONLY";
    case HealthState::GLOBAL_TRACKING: return "GLOBAL_TRACKING";
    case HealthState::DEGRADED: return "DEGRADED";
    case HealthState::LOST: return "LOST";
  }
  return "UNKNOWN";
}

void LocalizationHealthMonitor::reset(const HealthPolicy & policy)
{
  policy_ = policy;
  diagnostic_ = Diagnostic{};
  has_trusted_ = false;
  odom_seen_ = false;
  trusted_pose_.setIdentity();
  last_odom_stamp_s_ = 0.0;
  last_global_stamp_s_ = 0.0;
  faulted_ = false;
  fault_reason_.clear();
}

void LocalizationHealthMonitor::reset()
{
  reset(policy_);
}

void LocalizationHealthMonitor::observeOdom(bool valid, double stamp_s)
{
  diagnostic_.odom_valid = valid && std::isfinite(stamp_s);
  odom_seen_ = true;
  if (diagnostic_.odom_valid) {
    last_odom_stamp_s_ = stamp_s;
  }
  recompute();
}

bool LocalizationHealthMonitor::observeGlobalPose(
  const Eigen::Isometry3d & pose, bool converged, double stamp_s)
{
  diagnostic_.global_valid = converged && pose.matrix().allFinite() && std::isfinite(stamp_s);

  // 故障态下任何观测都不接受：必须显式 clearFault
  if (faulted_) {
    diagnostic_.consecutive_good = 0;
    ++diagnostic_.consecutive_bad;
    recompute();
    return false;
  }

  if (!diagnostic_.global_valid) {
    diagnostic_.consecutive_good = 0;
    ++diagnostic_.consecutive_bad;
    diagnostic_.reason = "GLOBAL_NOT_CONVERGED";
    recompute();
    return false;
  }

  // 单帧跳变：与**上一次可信**位姿比。被拒时绝不更新 trusted_pose_，
  // 否则错误位姿会把基准带偏，后面全跟着错。
  if (has_trusted_) {
    double trans_m = 0.0;
    double yaw_deg = 0.0;
    poseDelta(trusted_pose_, pose, &trans_m, &yaw_deg);
    diagnostic_.last_jump_m = trans_m;
    diagnostic_.last_yaw_jump_deg = yaw_deg;

    const bool jump = trans_m > policy_.max_position_jump_m ||
      yaw_deg > policy_.max_yaw_jump_deg;
    if (jump) {
      ++diagnostic_.rejected_jumps;
      diagnostic_.consecutive_good = 0;
      ++diagnostic_.consecutive_bad;
      diagnostic_.reason = (trans_m > policy_.max_position_jump_m) ?
        "POSITION_JUMP_REJECTED" : "YAW_JUMP_REJECTED";
      recompute();
      return false;
    }
  }

  trusted_pose_ = pose;
  has_trusted_ = true;
  diagnostic_.has_trusted_pose = true;
  last_global_stamp_s_ = stamp_s;
  ++diagnostic_.consecutive_good;
  // 一旦有好帧，坏帧计数清零（滞回的另一半：好坏各自连续）
  diagnostic_.consecutive_bad = 0;
  recompute();
  return true;
}

void LocalizationHealthMonitor::raiseFault(const char * reason)
{
  faulted_ = true;
  diagnostic_.consecutive_good = 0;
  fault_reason_ = reason != nullptr ? reason : "FAULT";
  diagnostic_.reason = fault_reason_.c_str();
  recompute();
}

void LocalizationHealthMonitor::clearFault()
{
  faulted_ = false;
  fault_reason_.clear();
  // 不允许"故障一清就恢复 TRACKING"：必须重新累积好帧
  diagnostic_.consecutive_good = 0;
  diagnostic_.reason = "RECOVERING";
  recompute();
}

void LocalizationHealthMonitor::recompute()
{
  diagnostic_.state = HealthState::LOST;

  // 还没收到过任何里程计：UNINITIALIZED，不是 LOST
  if (!odom_seen_) {
    diagnostic_.state = HealthState::UNINITIALIZED;
    diagnostic_.reason = "NO_DATA";
    return;
  }
  if (!diagnostic_.odom_valid) {
    diagnostic_.reason = "ODOM_INVALID";
    return;
  }
  if (faulted_) {
    // 保留故障原因，不要被泛化的 "FAULT" 盖掉
    diagnostic_.reason = fault_reason_.empty() ? "FAULT" : fault_reason_.c_str();
    return;
  }
  if (diagnostic_.consecutive_bad >= policy_.bad_frames_to_lost) {
    diagnostic_.reason = "GLOBAL_LOST";
    return;
  }
  if (diagnostic_.consecutive_bad >= policy_.bad_frames_to_degrade) {
    diagnostic_.state = HealthState::DEGRADED;
    return;
  }
  if (!has_trusted_) {
    diagnostic_.state = HealthState::ODOM_ONLY;
    diagnostic_.reason = "NO_GLOBAL_POSE";
    return;
  }
  if (diagnostic_.consecutive_good >= policy_.good_frames_to_track) {
    diagnostic_.state = HealthState::GLOBAL_TRACKING;
    diagnostic_.reason = "";
    return;
  }
  // 有可信位姿但还没连续确认：处于恢复/捕获中
  diagnostic_.state = HealthState::DEGRADED;
  if (diagnostic_.reason == nullptr || diagnostic_.reason[0] == '\0') {
    diagnostic_.reason = "ACQUIRING";
  }
}

}  // namespace localization
}  // namespace nvwa
