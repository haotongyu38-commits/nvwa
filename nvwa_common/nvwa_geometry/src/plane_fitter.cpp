#include "nvwa_geometry/plane_fitter.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <random>

namespace nvwa::geometry
{

Plane Plane::oriented_towards_camera_z() const
{
  Plane oriented = *this;
  if (normal.z() < 0.0) {
    oriented.normal = -oriented.normal;
    oriented.offset = -oriented.offset;
  }
  return oriented;
}

double angle_between_planes_deg(const Plane & a, const Plane & b)
{
  if (!a.valid || !b.valid) {
    return kNaN;
  }
  double cosine = std::abs(a.normal.normalized().dot(b.normal.normalized()));
  cosine = std::clamp(cosine, 0.0, 1.0);
  return std::acos(cosine) * 180.0 / M_PI;
}

bool planes_orthogonal(const Plane & a, const Plane & b, double tolerance_deg)
{
  const double angle = angle_between_planes_deg(a, b);
  if (!std::isfinite(angle)) {
    return false;
  }
  return std::abs(angle - 90.0) <= tolerance_deg;
}

PlaneFit fit_plane_lsq(const std::vector<Vec3> & points)
{
  PlaneFit fit;
  fit.stats.total = points.size();
  if (points.size() < 3) {
    return fit;
  }

  Vec3 centroid = Vec3::Zero();
  for (const Vec3 & point : points) {
    centroid += point;
  }
  centroid /= static_cast<double>(points.size());

  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const Vec3 & point : points) {
    const Vec3 delta = point - centroid;
    covariance += delta * delta.transpose();
  }
  covariance /= static_cast<double>(points.size());

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success) {
    return fit;
  }
  // 最小特征值对应的方向就是法向。
  const Vec3 normal = solver.eigenvectors().col(0).normalized();

  Plane plane;
  plane.normal = normal;
  plane.offset = -normal.dot(centroid);
  plane = plane.oriented_towards_camera_z();
  plane.valid = true;
  fit.plane = plane;

  double sum_squares = 0.0;
  for (const Vec3 & point : points) {
    const double distance = plane.signed_distance(point);
    sum_squares += distance * distance;
  }
  const double rms = std::sqrt(sum_squares / static_cast<double>(points.size()));
  fit.stats.rms_m = rms;

  // LSQ 没有"阈值"概念，用 3σ 反推内点数，便于和 RANSAC 结果可比。
  const double threshold = rms > 0.0 ? 3.0 * rms : 1e-9;
  int inliers = 0;
  for (const Vec3 & point : points) {
    if (std::abs(plane.signed_distance(point)) <= threshold) {
      ++inliers;
    }
  }
  fit.stats.inliers = inliers;
  fit.stats.inlier_ratio = static_cast<double>(inliers) / static_cast<double>(points.size());
  fit.stats.ok = std::isfinite(rms);
  return fit;
}

namespace
{
Plane plane_from_three(const Vec3 & a, const Vec3 & b, const Vec3 & c, bool * ok)
{
  Plane plane;
  const Vec3 normal = (b - a).cross(c - a);
  const double norm = normal.norm();
  if (!(norm > 1e-9)) {
    *ok = false;  // 三点共线
    return plane;
  }
  plane.normal = normal / norm;
  plane.offset = -plane.normal.dot(a);
  plane.valid = true;
  *ok = true;
  return plane;
}
}  // namespace

PlaneFit fit_plane_ransac(const std::vector<Vec3> & points, const PlaneRansacOptions & options)
{
  PlaneFit best;
  best.stats.total = points.size();
  if (points.size() < std::max<std::size_t>(3, options.min_points)) {
    return best;
  }

  // 固定种子：RANSAC 的结果必须可复现，否则测试与现场排查都没法对齐。
  std::mt19937 generator(options.seed);
  std::uniform_int_distribution<std::size_t> distribution(0, points.size() - 1);

  int best_inliers = -1;
  Plane best_plane;
  for (int iteration = 0; iteration < std::max(1, options.max_iterations); ++iteration) {
    bool ok = false;
    const Plane plane = plane_from_three(
      points[distribution(generator)], points[distribution(generator)],
      points[distribution(generator)], &ok);
    if (!ok) {
      continue;
    }
    int inliers = 0;
    for (const Vec3 & point : points) {
      if (std::abs(plane.signed_distance(point)) <= options.inlier_threshold_m) {
        ++inliers;
      }
    }
    if (inliers > best_inliers) {
      best_inliers = inliers;
      best_plane = plane;
    }
  }
  if (best_inliers <= 0) {
    return best;
  }

  best_plane = best_plane.oriented_towards_camera_z();
  const double ratio = static_cast<double>(best_inliers) / static_cast<double>(points.size());
  best.plane = best_plane;
  best.stats.inliers = best_inliers;
  best.stats.inlier_ratio = ratio;
  best.stats.ok = ratio >= options.min_inlier_ratio;
  return best;
}

PlaneFit fit_plane_robust(const std::vector<Vec3> & points, const PlaneRansacOptions & options)
{
  PlaneFit ransac = fit_plane_ransac(points, options);
  if (!ransac.plane.valid) {
    return ransac;
  }

  std::vector<Vec3> inliers;
  inliers.reserve(points.size());
  for (const Vec3 & point : points) {
    if (std::abs(ransac.plane.signed_distance(point)) <= options.inlier_threshold_m) {
      inliers.push_back(point);
    }
  }
  if (inliers.size() < 3) {
    return ransac;
  }

  PlaneFit refined = fit_plane_lsq(inliers);
  if (!refined.plane.valid) {
    return ransac;
  }

  // 用精修后的平面重新统计**全部**点的内点数：这才是"这个平面能解释多少点云"。
  int inliers_after = 0;
  double sum_squares = 0.0;
  for (const Vec3 & point : points) {
    const double distance = refined.plane.signed_distance(point);
    if (std::abs(distance) <= options.inlier_threshold_m) {
      ++inliers_after;
      sum_squares += distance * distance;
    }
  }
  refined.stats.total = points.size();
  refined.stats.inliers = inliers_after;
  refined.stats.inlier_ratio = static_cast<double>(inliers_after) / static_cast<double>(points.size());
  refined.stats.rms_m = inliers_after > 0
    ? std::sqrt(sum_squares / static_cast<double>(inliers_after))
    : kNaN;
  refined.stats.ok = refined.stats.inlier_ratio >= options.min_inlier_ratio;
  return refined;
}

}  // namespace nvwa::geometry
