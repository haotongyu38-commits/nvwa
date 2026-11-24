#include "point_lio_adapter/localization_mode.hpp"

namespace nvwa
{
namespace localization
{

const char * toString(LocalizationMode mode)
{
  switch (mode) {
    case LocalizationMode::ODOM_ONLY:
      return "ODOM_ONLY";
    case LocalizationMode::GLOBAL_RELOCALIZATION:
      return "GLOBAL_RELOCALIZATION";
  }
  return "UNKNOWN";
}

LocalizationOutput makeLocalizationOutput(
  LocalizationMode mode,
  const Eigen::Isometry3d & pose,
  const HealthInput & health,
  const VelocityCommand & cmd,
  std::uint32_t observation_sequence)
{
  LocalizationOutput out;
  out.mode = mode;
  out.observation_sequence = observation_sequence;

  // 故障优先：故障态下位姿与速度都不可信
  if (health.fault) {
    out.pose_valid = false;
    out.velocity_cmd_valid = false;
    out.reason = "FAULT";
    return out;
  }

  if (mode == LocalizationMode::ODOM_ONLY) {
    // 纯里程计：只报位置。**速度永远无效**——底盘由 STM32 自己闭环，
    // 上位机多给一份速度就是两个控制器打架。
    out.pose = pose;
    out.pose_valid = health.odom_valid;
    out.velocity_cmd_valid = false;
    out.reason = health.odom_valid ? "" : "ODOM_INVALID";
    return out;
  }

  // ---- GLOBAL_RELOCALIZATION ----
  const bool global_fresh =
    health.global_pose_valid && health.global_pose_age_s <= health.max_global_pose_age_s;

  if (!global_fresh) {
    // 关键：**不降级**成 odom_only 的运动控制。
    // 位姿与速度全部置为无效，交给上位机安全取消导航。
    out.pose_valid = false;
    out.velocity_cmd_valid = false;
    out.reason = health.global_pose_valid ? "GLOBAL_POSE_STALE" : "GLOBAL_POSE_INVALID";
    return out;
  }

  out.pose = pose;
  out.pose_valid = true;

  // 速度需要：全局有效 + 导航激活 + 指令新鲜
  const bool can_send_velocity = health.navigation_active && health.velocity_cmd_fresh;
  out.velocity_cmd_valid = can_send_velocity;
  if (can_send_velocity) {
    out.vx = cmd.vx;
    out.vy = cmd.vy;
    out.wz = cmd.wz;
    out.reason = "";
  } else {
    // 速度清零而不是保留上一帧：遗留速度是"车突然冲出去"的经典原因
    out.vx = 0.0;
    out.vy = 0.0;
    out.wz = 0.0;
    out.reason = health.navigation_active ? "VELOCITY_STALE" : "NAVIGATION_INACTIVE";
  }
  return out;
}

}  // namespace localization
}  // namespace nvwa
