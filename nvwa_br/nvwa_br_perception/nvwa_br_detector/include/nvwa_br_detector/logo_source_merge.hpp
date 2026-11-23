// logo 事实的双源融合：伺服节点的 2D 对齐事实 + logo_pnp 的单目位姿。
//
// 为什么需要融合而不是"谁能用就用谁"：两个源量的是同一块 logo，距离口径一致，
// 出现明显分歧只说明**其中至少一个错了**（检测框飘了、尺度错了、镜头脏了）。
// 这时候挑一个信，等于把错误当事实；正确做法是判 CONFLICT、谁都不用。
//
// 融合规则（纯函数，无 ROS 依赖，可单测）：
//   1. 单边新鲜 -> 用那一边。另一边过期/缺位不是"冲突"，只是没有证据。
//   2. 两边都新鲜且相对距离差 <= tolerance -> 用 2D 对齐事实。
//      理由：伺服节点的横滚/距离口径是给仲裁器用的，和最终动作同源。
//   3. 两边都新鲜但超过 tolerance -> CONFLICT。
//   4. 都不新鲜 -> NONE。
#pragma once
#include <cmath>
#include <cstdint>
#include <string>
namespace nvwa::detector
{
struct LogoSourceSample
{
  bool present = false;
  bool valid = false;
  double stamp_s = 0.0;
  double range_m = 0.0;
  double yaw_err_rad = 0.0;
  double score = 0.0;
};
enum class LogoSourcePick : std::uint8_t
{
  NONE = 0,
  SERVO_2D = 1,
  POSE_3D = 2,
  CONFLICT = 3,
};
struct LogoSourceMerge
{
  LogoSourcePick pick = LogoSourcePick::NONE;
  LogoSourceSample chosen;
  double relative_range_difference = 0.0;
  std::string reason;
};
inline bool logo_sample_fresh(
  const LogoSourceSample & sample, double now_s, double max_age_s)
{
  if (!sample.present || !sample.valid) {return false;}
  if (!std::isfinite(sample.stamp_s) || !std::isfinite(sample.range_m) ||
    !std::isfinite(sample.yaw_err_rad))
  {
    return false;
  }
  if (!std::isfinite(now_s) || !std::isfinite(max_age_s) || max_age_s <= 0.0) {return false;}
  const double age = now_s - sample.stamp_s;
  return age >= 0.0 && age <= max_age_s;
}
inline LogoSourceMerge merge_logo_sources(
  const LogoSourceSample & servo, const LogoSourceSample & pose, double now_s,
  double max_age_s, double relative_tolerance = 0.10)
{
  LogoSourceMerge out;
  const bool servo_fresh = logo_sample_fresh(servo, now_s, max_age_s);
  const bool pose_fresh = logo_sample_fresh(pose, now_s, max_age_s);
  if (!servo_fresh && !pose_fresh) {
    out.pick = LogoSourcePick::NONE;
    out.reason = "NO_FRESH_LOGO_SOURCE";
    return out;
  }
  // 单边可用：另一边没有证据，不构成冲突。
  if (servo_fresh && !pose_fresh) {
    out.pick = LogoSourcePick::SERVO_2D;
    out.chosen = servo;
    out.reason = "SERVO_2D_ONLY";
    return out;
  }
  if (pose_fresh && !servo_fresh) {
    out.pick = LogoSourcePick::POSE_3D;
    out.chosen = pose;
    out.reason = "POSE_3D_ONLY";
    return out;
  }
  // 两边都新鲜：先比距离。分母用较大的那个，避免小值放大比例。
  const double scale = std::max(std::fabs(servo.range_m), std::fabs(pose.range_m));
  out.relative_range_difference =
    scale > 0.0 ? std::fabs(servo.range_m - pose.range_m) / scale : 0.0;
  const double tolerance =
    std::isfinite(relative_tolerance) && relative_tolerance >= 0.0 ? relative_tolerance : 0.0;
  if (out.relative_range_difference <= tolerance) {
    out.pick = LogoSourcePick::SERVO_2D;
    out.chosen = servo;
    out.reason = "SERVO_2D_AGREES";
    return out;
  }
  // 分歧：**两个都不许用**。挑一个信就是拿错误当事实。
  out.pick = LogoSourcePick::CONFLICT;
  out.reason = "LOGO_SOURCE_RANGE_CONFLICT";
  out.chosen = LogoSourceSample{};
  return out;
}
}  // namespace nvwa::detector
