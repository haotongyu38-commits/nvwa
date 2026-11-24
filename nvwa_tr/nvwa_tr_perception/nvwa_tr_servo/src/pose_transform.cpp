#include "nvwa_tr_servo/pose_transform.hpp"

#include <cmath>
#include <utility>

namespace nvwa::servo
{
namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

bool finite_vec(const nvwa::facts::Vec3 & value)
{
  return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

// 数值与 frame_id 同源：光轴系失败时原样返回输入，不过滤、不猜测。
PoseTransformResult optical_fallback(
  const PoseTransformInput & input, const std::string & reason, std::string detail)
{
  PoseTransformResult result;
  result.position = input.position_camera;
  result.position_in_base = false;
  result.rotation = input.rotation_camera_logo;
  result.rotation_in_base = false;
  // 光轴系下这份矩阵仍是真实测量（frame_id 已经说明它是光轴系），所以 rotation_valid
  // 取决于"有没有姿态"，而不是"有没有转换成功"。
  result.rotation_valid = input.rotation_available;
  result.frame_id = nvwa::facts::kCameraOpticalFrame;
  result.reason = reason;
  result.detail = std::move(detail);
  if (input.rotation_available) {
    bool ill_defined = true;
    const double yaw = nvwa::facts::heading_about_z(input.rotation_camera_logo, &ill_defined);
    if (!ill_defined && std::isfinite(yaw)) {
      result.yaw_rad = yaw;
      result.yaw_valid = true;
    }
  }
  return result;
}

}  // namespace

PoseTransformResult transform_pose_to_base(
  const PoseTransformInput & input, const ExtrinsicProvider & provider,
  const nvwa::facts::CameraExtrinsic & static_extrinsic,
  const PoseTransformPolicy & policy)
{
  if (!finite_vec(input.position_camera)) {
    return optical_fallback(
      input, pose_reason::kInputNonFinite, "相机系位置含 NaN/Inf");
  }

  nvwa::facts::CameraExtrinsic extrinsic;
  if (policy.prefer_tf) {
    if (!provider) {
      return optical_fallback(
        input, pose_reason::kTfUnavailable, "policy=prefer_tf 但没有提供 TF 查询");
    }
    if (!std::isfinite(input.stamp_s)) {
      // 没有采集时刻就查不到"那一帧"的变换；拿最新变换顶替就是错的。
      return optical_fallback(
        input, pose_reason::kTfStampMissing, "缺少采集时刻，拒绝用最新变换代替");
    }
    std::string detail;
    if (!provider(input.stamp_s, extrinsic, detail)) {
      return optical_fallback(
        input, pose_reason::kTfUnavailable, detail.empty() ? "TF 查询失败" : detail);
    }
  } else {
    extrinsic = static_extrinsic;
  }

  if (!extrinsic.usable()) {
    return optical_fallback(
      input, pose_reason::kNoExtrinsic,
      extrinsic.unusable_reason.empty() ? "外参不可用" : extrinsic.unusable_reason);
  }

  PoseTransformResult result;
  result.position = nvwa::facts::camera_point_to_base(input.position_camera, extrinsic);
  result.position_in_base = finite_vec(result.position);
  result.frame_id = result.position_in_base ? std::string(nvwa::facts::kRobotBaseFrame)
                                            : std::string(nvwa::facts::kCameraOpticalFrame);
  result.reason = result.position_in_base ? pose_reason::kOk : pose_reason::kInputNonFinite;

  if (input.rotation_available) {
    // 位置和姿态必须用**同一个**外参；这里传的就是上面那个 extrinsic。
    result.rotation_in_base = nvwa::facts::camera_rotation_to_base(
      input.rotation_camera_logo, extrinsic, result.rotation);
    result.rotation_valid = result.rotation_in_base;
    if (result.rotation_in_base) {
      bool ill_defined = true;
      const double yaw = nvwa::facts::heading_about_z(result.rotation, &ill_defined);
      if (!ill_defined && std::isfinite(yaw)) {
        result.yaw_rad = yaw;
        result.yaw_valid = true;
      }
    } else {
      result.rotation = input.rotation_camera_logo;
    }
  }
  return result;
}
}  // namespace nvwa::servo
