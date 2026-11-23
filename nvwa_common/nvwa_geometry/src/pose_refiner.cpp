#include "nvwa_geometry/pose_refiner.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace nvwa::geometry
{

namespace
{
Eigen::Matrix3d skew(const Vec3 & v)
{
  Eigen::Matrix3d matrix;
  matrix << 0.0, -v.z(), v.y(),
    v.z(), 0.0, -v.x(),
    -v.y(), v.x(), 0.0;
  return matrix;
}
}  // namespace

std::vector<double> reprojection_residuals(
  const std::array<Vec3, kNumCorners> & object_corners, const std::vector<Keypoint2D> & observed,
  const CameraModel & camera, const Iso3 & pose_cam_from_object)
{
  std::vector<double> residuals;
  residuals.reserve(observed.size());
  const Eigen::Matrix3d rotation = pose_cam_from_object.linear();
  const Vec3 translation = pose_cam_from_object.translation();

  for (const Keypoint2D & keypoint : observed) {
    if (!keypoint.usable()) {
      continue;
    }
    if (keypoint.idx < 0 || keypoint.idx >= kNumCorners) {
      residuals.push_back(std::numeric_limits<double>::infinity());
      continue;
    }
    const Vec3 point_cam = rotation * object_corners[static_cast<std::size_t>(keypoint.idx)] +
      translation;
    bool valid = false;
    const Vec2 projected = camera.project(point_cam, &valid);
    if (!valid) {
      // 解把这个角点放到相机后方：这条解不成立，不许当成"残差很大"。
      residuals.push_back(std::numeric_limits<double>::infinity());
      continue;
    }
    residuals.push_back((projected - Vec2{keypoint.u, keypoint.v}).norm());
  }
  return residuals;
}

double weighted_rms_px(
  const std::array<Vec3, kNumCorners> & object_corners, const std::vector<Keypoint2D> & observed,
  const CameraModel & camera, const Iso3 & pose_cam_from_object, double weight_v1)
{
  const Eigen::Matrix3d rotation = pose_cam_from_object.linear();
  const Vec3 translation = pose_cam_from_object.translation();
  double sum = 0.0;
  double weight_sum = 0.0;

  for (const Keypoint2D & keypoint : observed) {
    const double weight = keypoint.weight(weight_v1);
    if (!(weight > 0.0) || keypoint.idx < 0 || keypoint.idx >= kNumCorners) {
      continue;
    }
    const Vec3 point_cam = rotation * object_corners[static_cast<std::size_t>(keypoint.idx)] +
      translation;
    bool valid = false;
    const Vec2 projected = camera.project(point_cam, &valid);
    if (!valid) {
      return std::numeric_limits<double>::infinity();
    }
    const double residual = (projected - Vec2{keypoint.u, keypoint.v}).norm();
    sum += weight * residual * residual;
    weight_sum += weight;
  }
  if (!(weight_sum > 0.0)) {
    return kNaN;
  }
  return std::sqrt(sum / weight_sum);
}

RefineResult refine_pose(
  const std::array<Vec3, kNumCorners> & object_corners, const std::vector<Keypoint2D> & observed,
  const CameraModel & camera, const Iso3 & initial_pose, const RefineOptions & options)
{
  RefineResult result;
  result.pose_cam_from_object = initial_pose;

  std::vector<const Keypoint2D *> used;
  used.reserve(observed.size());
  for (const Keypoint2D & keypoint : observed) {
    if (keypoint.usable() && keypoint.idx >= 0 && keypoint.idx < kNumCorners) {
      used.push_back(&keypoint);
    }
  }
  result.used_points = static_cast<int>(used.size());
  if (used.size() < 3 || !camera.k.valid()) {
    return result;
  }

  Iso3 pose = initial_pose;
  double previous_cost = std::numeric_limits<double>::infinity();

  for (int iteration = 0; iteration < std::max(1, options.max_iterations); ++iteration) {
    Eigen::Matrix<double, 6, 6> normal_matrix = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> gradient = Eigen::Matrix<double, 6, 1>::Zero();
    double cost = 0.0;

    for (const Keypoint2D * keypoint : used) {
      const Vec3 point_cam =
        pose.linear() * object_corners[static_cast<std::size_t>(keypoint->idx)] + pose.translation();
      if (!(point_cam.z() > 1e-6)) {
        // 迭代中途跑到相机后方：这个初值不可用。
        result.ok = false;
        return result;
      }
      const double inv_z = 1.0 / point_cam.z();
      const Vec2 projected{
        camera.k.fx * point_cam.x() * inv_z + camera.k.cx,
        camera.k.fy * point_cam.y() * inv_z + camera.k.cy};

      const Vec2 residual = projected - Vec2{keypoint->u, keypoint->v};
      const double residual_norm = residual.norm();

      // Huber 权：一个大残差不许和一堆小残差同权，否则一个遮挡错点就把位姿拽走。
      double weight = keypoint->weight(options.weight_v1);
      if (options.huber_delta_px > 0.0 && residual_norm > options.huber_delta_px) {
        weight *= options.huber_delta_px / residual_norm;
      }
      cost += weight * residual_norm * residual_norm;

      Eigen::Matrix<double, 2, 3> jacobian_projection;
      jacobian_projection(0, 0) = camera.k.fx * inv_z;
      jacobian_projection(0, 1) = 0.0;
      jacobian_projection(0, 2) = -camera.k.fx * point_cam.x() * inv_z * inv_z;
      jacobian_projection(1, 0) = 0.0;
      jacobian_projection(1, 1) = camera.k.fy * inv_z;
      jacobian_projection(1, 2) = -camera.k.fy * point_cam.y() * inv_z * inv_z;

      Eigen::Matrix<double, 3, 6> jacobian_pose;
      jacobian_pose.block<3, 3>(0, 0) = -skew(point_cam);
      jacobian_pose.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity();

      const Eigen::Matrix<double, 2, 6> jacobian = jacobian_projection * jacobian_pose;
      normal_matrix += weight * jacobian.transpose() * jacobian;
      gradient += weight * jacobian.transpose() * residual;
    }

    normal_matrix.diagonal().array() += 1e-12;
    const Eigen::Matrix<double, 6, 1> step = normal_matrix.ldlt().solve(-gradient);
    if (!step.allFinite()) {
      break;
    }

    // 左乘增量：在相机系里走一步。
    Iso3 increment = Iso3::Identity();
    increment.linear() =
      Eigen::AngleAxisd(step.head<3>().norm(), step.head<3>().norm() > 1e-12
      ? Eigen::Vector3d(step.head<3>() / step.head<3>().norm())
      : Eigen::Vector3d::UnitZ()).toRotationMatrix();
    increment.translation() = step.tail<3>();
    pose = increment * pose;

    result.iterations = iteration + 1;
    if (std::abs(previous_cost - cost) < options.step_tolerance ||
      step.head<3>().norm() + step.tail<3>().norm() < options.step_tolerance)
    {
      previous_cost = cost;
      break;
    }
    previous_cost = cost;
  }

  result.pose_cam_from_object = pose;
  result.weighted_rms_px = weighted_rms_px(object_corners, observed, camera, pose, options.weight_v1);

  double max_residual = 0.0;
  const auto residuals = reprojection_residuals(object_corners, observed, camera, pose);
  for (double residual : residuals) {
    if (!std::isfinite(residual)) {
      max_residual = std::numeric_limits<double>::infinity();
      break;
    }
    max_residual = std::max(max_residual, residual);
  }
  result.max_abs_residual_px = max_residual;

  result.ok = std::isfinite(result.weighted_rms_px) && std::isfinite(result.max_abs_residual_px);
  return result;
}

bool poses_equivalent(
  const Iso3 & a, const Iso3 & b, double rotation_tolerance_deg, double translation_tolerance_m)
{
  const Eigen::Matrix3d delta_rotation = a.linear().transpose() * b.linear();
  const double angle_deg = Eigen::AngleAxisd(delta_rotation).angle() * 180.0 / M_PI;
  const double translation_delta = (a.translation() - b.translation()).norm();
  return angle_deg <= rotation_tolerance_deg && translation_delta <= translation_tolerance_m;
}

double yaw_from_pose(const Iso3 & pose_cam_from_object)
{
  // 物体的 +X 轴投到相机水平面（相机光学系里"上"是 -Y，水平面是 XZ）。
  const Vec3 axis = pose_cam_from_object.linear() * Vec3{1.0, 0.0, 0.0};
  if (!std::isfinite(axis.x()) || !std::isfinite(axis.z())) {
    return kNaN;
  }
  if (std::abs(axis.x()) < 1e-12 && std::abs(axis.z()) < 1e-12) {
    return kNaN;  // 物体竖轴与光轴重合，yaw 不可观测
  }
  // 从 +X 朝 +Z 量（绕相机"上"轴 -Y 的右手旋转）。
  return normalize_angle_rad(std::atan2(axis.z(), axis.x()));
}

double tilt_deg_from_pose(const Iso3 & pose_cam_from_object)
{
  const Vec3 up_object = pose_cam_from_object.linear() * Vec3{0.0, 0.0, 1.0};
  const Vec3 up_camera{0.0, -1.0, 0.0};  // 光学系里"上"是 -Y
  double cosine = up_object.normalized().dot(up_camera);
  cosine = std::clamp(cosine, -1.0, 1.0);
  return std::acos(cosine) * 180.0 / M_PI;
}

}  // namespace nvwa::geometry
