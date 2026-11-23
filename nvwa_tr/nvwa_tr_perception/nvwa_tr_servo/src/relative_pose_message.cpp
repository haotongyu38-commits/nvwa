#include "nvwa_tr_servo/relative_pose_message.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace nvwa::servo
{
namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}  // namespace

nvwa_interfaces::msg::RelativeTargetPose make_relative_pose_message(
  const LogoPoseFact & fact, const PoseTransformResult & pose)
{
  nvwa_interfaces::msg::RelativeTargetPose message;
  message.target_id = "logo";
  message.header.frame_id = pose.frame_id;

  // 位置：数值与 frame_id 同源，由变换层保证（光轴系就是原值）。
  message.x_m = pose.position.x;
  message.y_m = pose.position.y;
  message.z_m = pose.position.z;

  if (pose.rotation_valid) {
    for (std::size_t index = 0; index < 9; ++index) {
      message.rotation_target[index] = pose.rotation[index / 3][index % 3];
    }
    message.rotation_valid = true;
  } else {
    // 不可观测 = 九个数全 NaN。默认的单位矩阵会让下游以为"目标正对着"。
    for (auto & value : message.rotation_target) {
      value = kNaN;
    }
    message.rotation_valid = false;
  }

  // yaw 是"绕 frame_id 的 z 轴"的朝向；退化（如车体系下的竖立平面）时如实给 NaN。
  message.yaw_rad = pose.yaw_valid ? pose.yaw_rad : kNaN;

  const RelativePoseFields fields = relative_pose_fields(fact);
  message.covariance = {{fields.covariance[0], fields.covariance[1], fields.covariance[2]}};
  message.reprojection_error_px = std::isfinite(fields.reprojection_error_px)
                                    ? static_cast<float>(fields.reprojection_error_px)
                                    : NAN;
  // valid 只表达"参考点平移可用"。姿态是否可用看 rotation_valid / yaw_rad。
  message.valid = fields.valid;
  message.source_level = static_cast<uint8_t>(std::max(0, fields.source_level));
  message.reason = fields.reason;
  return message;
}

nvwa_interfaces::msg::RelativeTargetPose make_lost_relative_pose()
{
  nvwa_interfaces::msg::RelativeTargetPose message;
  message.target_id = "logo";
  message.x_m = kNaN;
  message.y_m = kNaN;
  message.z_m = kNaN;
  message.yaw_rad = kNaN;
  for (auto & value : message.rotation_target) {
    value = kNaN;
  }
  message.rotation_valid = false;
  message.covariance = {{kNaN, kNaN, kNaN}};
  message.reprojection_error_px = NAN;
  message.valid = false;
  message.source_level = 3;
  message.reason = "LOST";
  return message;
}
}  // namespace nvwa::servo
