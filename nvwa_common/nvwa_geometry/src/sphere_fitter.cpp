#include "nvwa_geometry/sphere_fitter.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>

namespace nvwa::geometry
{

bool radius_consistent(double radius_m, const SpherePrior & prior, double tolerance_m)
{
  if (!prior.valid() || !std::isfinite(radius_m)) {
    return false;
  }
  const double slack = std::max(0.0, tolerance_m);
  return radius_m >= prior.min_radius_m - slack && radius_m <= prior.max_radius_m + slack;
}

SphereFit fit_sphere_algebraic(const std::vector<Vec3> & points, std::size_t min_points)
{
  SphereFit fit;
  fit.total = points.size();
  if (points.size() < std::max<std::size_t>(4, min_points)) {
    return fit;
  }

  const auto n = static_cast<Eigen::Index>(points.size());
  Eigen::MatrixXd matrix(n, 4);
  Eigen::VectorXd rhs(n);
  for (Eigen::Index i = 0; i < n; ++i) {
    const Vec3 & point = points[static_cast<std::size_t>(i)];
    matrix(i, 0) = 2.0 * point.x();
    matrix(i, 1) = 2.0 * point.y();
    matrix(i, 2) = 2.0 * point.z();
    matrix(i, 3) = 1.0;
    rhs(i) = point.squaredNorm();
  }

  // Kasa 代数拟合：闭式解，但对半球面/遮挡会系统性偏小。
  const Eigen::Vector4d solution =
    matrix.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(rhs);
  const Vec3 center{solution(0), solution(1), solution(2)};
  const double radius_squared = solution(3) + center.squaredNorm();
  if (!std::isfinite(radius_squared) || radius_squared <= 0.0) {
    return fit;
  }

  fit.center = center;
  fit.radius_m = std::sqrt(radius_squared);

  double sum_squares = 0.0;
  for (const Vec3 & point : points) {
    const double residual = (point - center).norm() - fit.radius_m;
    sum_squares += residual * residual;
  }
  fit.rms_m = std::sqrt(sum_squares / static_cast<double>(points.size()));
  fit.inliers = static_cast<int>(points.size());
  fit.ok = std::isfinite(fit.radius_m);
  return fit;
}

SphereFit refine_sphere(const std::vector<Vec3> & points, const SphereFit & initial, int iterations)
{
  SphereFit fit = initial;
  if (!std::isfinite(fit.radius_m) || points.size() < 4) {
    fit.ok = false;
    return fit;
  }

  Vec3 center = fit.center;
  double radius = fit.radius_m;

  for (int iteration = 0; iteration < std::max(1, iterations); ++iteration) {
    Eigen::Matrix4d normal_matrix = Eigen::Matrix4d::Zero();
    Eigen::Vector4d gradient = Eigen::Vector4d::Zero();
    double sum_squares = 0.0;

    for (const Vec3 & point : points) {
      const Vec3 delta = point - center;
      const double distance = delta.norm();
      if (!(distance > 1e-9)) {
        continue;
      }
      const double residual = distance - radius;
      sum_squares += residual * residual;

      Eigen::Vector4d jacobian;
      jacobian.head<3>() = -delta / distance;
      jacobian(3) = -1.0;
      normal_matrix += jacobian * jacobian.transpose();
      gradient += jacobian * residual;
    }

    // 轻微阻尼：点云接近共面时法方程会病态。
    normal_matrix.diagonal().array() += 1e-9;
    const Eigen::Vector4d step = normal_matrix.ldlt().solve(-gradient);
    if (!step.allFinite()) {
      break;
    }
    center += step.head<3>();
    radius += step(3);
    if (step.norm() < 1e-10) {
      break;
    }
  }

  double sum_squares = 0.0;
  for (const Vec3 & point : points) {
    const double residual = (point - center).norm() - radius;
    sum_squares += residual * residual;
  }

  fit.center = center;
  fit.radius_m = radius;
  fit.rms_m = std::sqrt(sum_squares / static_cast<double>(points.size()));
  fit.ok = std::isfinite(fit.rms_m) && radius > 0.0;
  return fit;
}

SphereFit fit_sphere(const std::vector<Vec3> & points, const SphereFitOptions & options)
{
  SphereFit algebraic = fit_sphere_algebraic(points, std::max<std::size_t>(4, options.min_points));
  if (!algebraic.ok) {
    algebraic.total = points.size();
    return algebraic;
  }

  SphereFit refined = refine_sphere(points, algebraic, options.refine_iterations);

  int inliers = 0;
  double sum_squares = 0.0;
  for (const Vec3 & point : points) {
    const double residual = (point - refined.center).norm() - refined.radius_m;
    if (std::abs(residual) <= options.inlier_threshold_m) {
      ++inliers;
      sum_squares += residual * residual;
    }
  }

  refined.total = points.size();
  refined.inliers = inliers;
  refined.rms_m = inliers > 0 ? std::sqrt(sum_squares / static_cast<double>(inliers)) : kNaN;
  // 内点太少说明这块点云根本不是球（或者被别的结构污染）。
  refined.ok = inliers >= static_cast<int>(std::max<std::size_t>(4, options.min_points));
  return refined;
}

}  // namespace nvwa::geometry
