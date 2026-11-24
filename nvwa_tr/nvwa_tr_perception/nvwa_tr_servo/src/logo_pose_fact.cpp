#include "nvwa_tr_servo/logo_pose_fact.hpp"

#include <cmath>
#include <limits>

#include <opencv2/calib3d.hpp>

#include "nvwa_tr_servo/logo_pose.hpp"

namespace nvwa::servo
{
namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

bool all_finite(const cv::Vec3d & value)
{
  return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

// Rodrigues 对极端 rvec（例如 1e308）不会报错，只会产出一个**有限但毫无意义**的
// 旋转矩阵。只查 isfinite 拦不住它，必须校验行列式为 1（正交矩阵判据）。
bool rotation_is_orthonormal(const cv::Matx33d & rotation)
{
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      if (!std::isfinite(rotation(row, column))) {
        return false;
      }
    }
  }
  return std::abs(cv::determinant(rotation) - 1.0) <= 1e-6;
}
}  // namespace

LogoPoseFact bearing_only_fact(
  const AlignmentSample & sample, const Intrinsics & intrinsics,
  const LogoPoseFactInputs & inputs, const std::string & reason)
{
  LogoPoseFact fact;
  fact.valid = false;
  fact.source_level = kFactSourceBearing;
  fact.bearing_only = true;
  // 空串在事实里的含义是"有效且无保留"，所以降级必须自带原因。
  fact.reason = reason.empty() ? "BEARING_ONLY" : reason;
  fact.x_m = kNaN;
  fact.y_m = kNaN;
  fact.z_m = kNaN;
  fact.reprojection_error_px = kNaN;

  const LogoPoseResult pose = bearing_only_pose(
    BBoxPx{sample.corners[0].x, sample.corners[0].y, sample.corners[2].x, sample.corners[2].y},
    intrinsics, inputs.logo_width_m, inputs.min_width_px);
  fact.yaw_rad = pose.yaw_rad;
  fact.bearing_yaw_rad = pose.yaw_rad;
  fact.yaw_valid = std::isfinite(pose.yaw_rad);
  // 方位估计能给出的距离只有"框宽反推的范围"，且它不等于参考点直线距离：
  // 用 range_m 这个弱字段承载，绝不写进 x/y/z 假装是米制位姿。
  fact.range_m = std::isfinite(pose.z_m) ? pose.z_m : kNaN;
  return fact;
}

RelativePoseFields relative_pose_fields(const LogoPoseFact & fact)
{
  RelativePoseFields fields;
  fields.x_m = fact.x_m;
  fields.y_m = fact.y_m;
  fields.z_m = fact.z_m;
  // 二义/降级时 yaw 一律 NaN：宁可不给，也不给一个看起来正常的数。
  fields.yaw_rad = fact.yaw_valid ? fact.yaw_rad : kNaN;
  fields.covariance = {{kNaN, kNaN, kNaN}};
  fields.reprojection_error_px = fact.reprojection_error_px;
  fields.valid = fact.valid;
  fields.source_level = fact.source_level;
  fields.reason = fact.reason;
  return fields;
}

LogoPoseFact derive_logo_pose_fact(
  const PnpResult & pnp, const AlignmentSample & sample, const Intrinsics & intrinsics,
  const LogoPoseFactInputs & inputs)
{
  if (!pnp.valid) {
    return bearing_only_fact(
      sample, intrinsics, inputs, pnp.reason.empty() ? "PNP_INVALID" : pnp.reason);
  }
  // valid=true 却没有任何候选位姿：rvec/tvec 仍是默认 (0,0,0)，反投会得到"看起来正常"
  // 的坐标。这是已经踩过的坑，必须在这里挡住。
  if (!pnp.has_candidate_pose) {
    return bearing_only_fact(sample, intrinsics, inputs, "POSE_MISSING");
  }
  // 进入几何计算前把**所有**输入都验一遍：rvec 某一维是 NaN 时 cv::Rodrigues
  // 不会报错，只会静默产出 NaN 矩阵，最后得到一堆 NaN 坐标。
  if (!all_finite(pnp.rvec) || !all_finite(pnp.tvec) || !all_finite(inputs.reference_object_m)) {
    return bearing_only_fact(sample, intrinsics, inputs, "NONFINITE_POSE_INPUT");
  }
  const cv::Vec3d & tvec = pnp.tvec;
  if (!(tvec[2] > 0.0)) {
    return bearing_only_fact(sample, intrinsics, inputs, "POSE_NOT_FORWARD");
  }

  cv::Matx33d rotation;
  cv::Rodrigues(pnp.rvec, rotation);
  if (!rotation_is_orthonormal(rotation)) {
    return bearing_only_fact(sample, intrinsics, inputs, "DEGENERATE_ROTATION");
  }
  const cv::Vec3d reference_camera = rotation * inputs.reference_object_m + tvec;
  // 结果二次检查：旋转矩阵自身出问题（数值退化）时上面那步不会抛异常。
  if (!all_finite(reference_camera)) {
    return bearing_only_fact(sample, intrinsics, inputs, "NONFINITE_POSE_RESULT");
  }

  LogoPoseFact fact;
  fact.valid = true;
  fact.bearing_only = false;
  // 倾角二义：PnP 确实解出来了，但两个镜像解的位置不同，拿去做精放等于赌运气。
  // 因此 valid 保持 true（求解成功），而 source_level 降到 L1（只够抓取）。
  fact.source_level = pnp.tilt_ambiguous ? kFactSourceAmbiguous : kFactSourcePnp;
  fact.reason = pnp.reason;
  if (pnp.tilt_ambiguous && fact.reason.empty()) {
    fact.reason = "PLANAR_AMBIGUOUS";
  }
  fact.x_m = reference_camera[0];
  fact.y_m = reference_camera[1];
  fact.z_m = reference_camera[2];
  // 二义时 yaw 无意义。不能依赖上游一定传 NaN：这里**强制**作废。
  const bool yaw_usable = !pnp.tilt_ambiguous && std::isfinite(pnp.yaw_rad);
  fact.yaw_rad = yaw_usable ? pnp.yaw_rad : kNaN;
  fact.yaw_valid = yaw_usable;
  // 姿态矩阵如实带出（位置与姿态用同一个外参一起变换，见 pose_transform）。
  // 二义解的旋转不可信，一并作废 —— 只作废 yaw 而留着矩阵是自相矛盾。
  if (yaw_usable) {
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        fact.rotation_camera_logo[row][column] = rotation(row, column);
      }
    }
    fact.rotation_valid = true;
  }
  // 精放授权恒为 false：没有不确定度模型就无法证明达到放置容差。
  fact.precise_placement_allowed = false;
  fact.reprojection_error_px = pnp.rms_px;
  fact.range_m = pnp.range_m;
  return fact;
}
}  // namespace nvwa::servo
