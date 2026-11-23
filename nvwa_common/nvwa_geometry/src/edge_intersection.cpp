#include "nvwa_geometry/edge_intersection.hpp"

#include <Eigen/Dense>

#include <cmath>

namespace nvwa::geometry
{

namespace
{
bool finite3(const Vec3 & v)
{
  return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}
}  // namespace

std::optional<Line> intersect_planes(const Plane & a, const Plane & b, double min_sine)
{
  if (!a.valid || !b.valid) {
    return std::nullopt;
  }
  const Vec3 na = a.normal.normalized();
  const Vec3 nb = b.normal.normalized();
  Vec3 direction = na.cross(nb);
  const double sine = direction.norm();
  if (!(sine > min_sine)) {
    return std::nullopt;  // 近平行：交线方向不可信
  }
  direction /= sine;

  // 在交线上取"离原点最近"的那个点：解 3x3 方程组（第三行是方向约束）。
  Eigen::Matrix3d matrix;
  matrix.row(0) = na.transpose();
  matrix.row(1) = nb.transpose();
  matrix.row(2) = direction.transpose();
  Eigen::Vector3d rhs(-a.offset, -b.offset, 0.0);

  Eigen::FullPivLU<Eigen::Matrix3d> lu(matrix);
  if (!lu.isInvertible()) {
    return std::nullopt;
  }
  const Vec3 origin = lu.solve(rhs);
  if (!finite3(origin)) {
    return std::nullopt;
  }
  Line line;
  line.origin = origin;
  line.direction = direction;
  return line;
}

std::optional<Vec3> intersect_three_planes(
  const Plane & a, const Plane & b, const Plane & c, double min_determinant)
{
  if (!a.valid || !b.valid || !c.valid) {
    return std::nullopt;
  }
  Eigen::Matrix3d matrix;
  matrix.row(0) = a.normal.normalized().transpose();
  matrix.row(1) = b.normal.normalized().transpose();
  matrix.row(2) = c.normal.normalized().transpose();
  const double determinant = matrix.determinant();
  if (!(std::abs(determinant) > min_determinant)) {
    // 三个面接近共轴（例如两个面近平行）：解对噪声极敏感，宁可没有角点。
    return std::nullopt;
  }
  const Eigen::Vector3d rhs(-a.offset, -b.offset, -c.offset);
  const Vec3 point = matrix.fullPivLu().solve(rhs);
  if (!finite3(point)) {
    return std::nullopt;
  }
  return point;
}

std::optional<Vec3> closest_point_of_lines(const Line & a, const Line & b, double max_distance_m)
{
  const Vec3 da = a.direction.normalized();
  const Vec3 db = b.direction.normalized();
  const Vec3 w0 = a.origin - b.origin;
  const double aa = da.dot(da);
  const double bb = da.dot(db);
  const double cc = db.dot(db);
  const double dd = da.dot(w0);
  const double ee = db.dot(w0);
  const double denominator = aa * cc - bb * bb;
  if (!(std::abs(denominator) > 1e-12)) {
    return std::nullopt;  // 平行：没有唯一最近点
  }
  const double sc = (bb * ee - cc * dd) / denominator;
  const double tc = (aa * ee - bb * dd) / denominator;
  const Vec3 pa = a.origin + sc * da;
  const Vec3 pb = b.origin + tc * db;
  if (!finite3(pa) || !finite3(pb)) {
    return std::nullopt;
  }
  if ((pa - pb).norm() > max_distance_m) {
    // 两条棱不在同一处相交：说明面的分配错了，或者点云里有别的结构。
    return std::nullopt;
  }
  return 0.5 * (pa + pb);
}

std::optional<Vec3> intersect_line_plane(const Line & line, const Plane & plane, double min_cosine)
{
  if (!plane.valid) {
    return std::nullopt;
  }
  const Vec3 direction = line.direction.normalized();
  const double cosine = plane.normal.normalized().dot(direction);
  if (std::abs(cosine) < min_cosine) {
    return std::nullopt;
  }
  const double t = -(plane.signed_distance(line.origin)) / cosine;
  const Vec3 point = line.origin + t * direction;
  if (!finite3(point)) {
    return std::nullopt;
  }
  return point;
}

std::optional<Vec3> intersect_ray_plane(
  const CameraModel & camera, const Vec2 & pixel, const Plane & plane)
{
  if (!plane.valid || !camera.k.valid()) {
    return std::nullopt;
  }
  const Vec3 direction = camera.ray(pixel.x(), pixel.y());
  if (!finite3(direction)) {
    return std::nullopt;
  }
  const double cosine = plane.normal.normalized().dot(direction);
  if (std::abs(cosine) < 0.05) {
    return std::nullopt;
  }
  const double t = -(plane.offset) / cosine;  // 相机原点在 0
  if (!(t > 0.0) || !std::isfinite(t)) {
    return std::nullopt;  // 平面在相机后方
  }
  const Vec3 point = t * direction;
  if (!finite3(point)) {
    return std::nullopt;
  }
  return point;
}

}  // namespace nvwa::geometry
