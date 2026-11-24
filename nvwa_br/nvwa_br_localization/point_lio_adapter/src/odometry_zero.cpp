#include "point_lio_adapter/odometry_zero.hpp"

#include <cmath>

namespace nvwa
{
namespace localization
{

namespace
{
bool poseUsable(const Eigen::Isometry3d & T)
{
  return T.matrix().allFinite();
}
}  // namespace

void OdometryZero::reset(const Options & options)
{
  options_ = options;
  status_ = Status{};
  T_odom_base_at_freeze_.setIdentity();
  has_previous_ = false;
  previous_stamp_s_ = 0.0;
}

void OdometryZero::reset()
{
  reset(options_);
}

bool OdometryZero::observe(
  const Eigen::Isometry3d & T_odom_base,
  const Eigen::Matrix<double, 6, 1> & twist,
  double stamp_s)
{
  // 1) 位姿/时间戳非法：不能参与静止判定，也不能带病累计
  if (!poseUsable(T_odom_base) || !std::isfinite(stamp_s)) {
    status_.static_samples = 0;
    return false;
  }

  // 2) 断流检测：中点间隔太大说明数据断了，之前的"连续静止"不算数
  if (has_previous_ && (stamp_s - previous_stamp_s_) > options_.max_sample_gap_s) {
    status_.static_samples = 0;
    ++status_.gap_resets;
  }
  // 3) 时间倒流同样不可信（Point-LIO 重启、rosbag 跳帧）。
  //    这一帧本身也不能用来建立连续性，直接作废。
  if (has_previous_ && stamp_s < previous_stamp_s_) {
    status_.static_samples = 0;
    ++status_.gap_resets;
    has_previous_ = true;
    previous_stamp_s_ = stamp_s;
    status_.last_stamp_s = stamp_s;
    return false;
  }

  has_previous_ = true;
  previous_stamp_s_ = stamp_s;
  status_.last_stamp_s = stamp_s;

  // 4) 静止判定：线速度与角速度同时低于阈值
  const double linear = std::sqrt(
    twist[0] * twist[0] + twist[1] * twist[1] + twist[2] * twist[2]);
  const double angular = std::sqrt(
    twist[3] * twist[3] + twist[4] * twist[4] + twist[5] * twist[5]);
  const bool finite_twist = std::isfinite(linear) && std::isfinite(angular);

  if (finite_twist && linear < options_.static_linear_eps &&
    angular < options_.static_angular_eps)
  {
    ++status_.static_samples;
  } else {
    if (status_.static_samples > 0) {
      ++status_.motion_resets;
    }
    status_.static_samples = 0;
  }

  status_.static_confirmed = status_.static_samples >= options_.min_static_samples;

  // 5) 冻结：只做一次，且必须满足静止条件
  if (!status_.frozen && status_.static_confirmed) {
    T_odom_base_at_freeze_ = T_odom_base;
    status_.frozen = true;
    status_.has_freeze_pose = true;
    status_.freeze_pose = T_odom_base;
    return true;
  }
  return status_.static_confirmed;
}

bool OdometryZero::apply(
  const Eigen::Isometry3d & T_odom_base,
  double stamp_s,
  Eigen::Isometry3d * out) const
{
  if (!status_.frozen || out == nullptr) {
    return false;
  }
  if (!poseUsable(T_odom_base) || !std::isfinite(stamp_s)) {
    return false;
  }
  // 过期位姿不许当当前位置用（AGENTS: unobservable or stale -> UNKNOWN）
  if (std::abs(stamp_s - status_.last_stamp_s) > options_.max_pose_age_s) {
    return false;
  }
  const Eigen::Isometry3d result = T_odom_base_at_freeze_.inverse() * T_odom_base;
  if (!result.matrix().allFinite()) {
    return false;
  }
  *out = result;
  return true;
}

}  // namespace localization
}  // namespace nvwa
