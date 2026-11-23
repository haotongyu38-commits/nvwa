#include "nvwa_geometry/cuboid_model.hpp"

#include <algorithm>

namespace nvwa::geometry
{

std::array<Vec3, kNumCorners> cuboid_object_corners(const CuboidSpec & spec)
{
  const double hx = 0.5 * spec.side_x;
  const double hy = 0.5 * spec.side_y;
  const double sz = spec.side_z;
  return {
    Vec3{-hx, -hy, 0.0}, Vec3{hx, -hy, 0.0}, Vec3{hx, hy, 0.0}, Vec3{-hx, hy, 0.0},
    Vec3{-hx, -hy, sz}, Vec3{hx, -hy, sz}, Vec3{hx, hy, sz}, Vec3{-hx, hy, sz},
  };
}

std::array<int, 3> cuboid_corner_faces(int corner)
{
  switch (corner) {
    case 0:
      return {0, 2, 4};
    case 1:
      return {0, 2, 5};
    case 2:
      return {0, 3, 5};
    case 3:
      return {0, 3, 4};
    case 4:
      return {1, 2, 4};
    case 5:
      return {1, 2, 5};
    case 6:
      return {1, 3, 5};
    case 7:
      return {1, 3, 4};
    default:
      return {-1, -1, -1};
  }
}

std::array<int, 4> cuboid_face_corners(int face)
{
  switch (face) {
    case 0:
      return {0, 3, 2, 1};  // -Z（从下方看才是逆时针）
    case 1:
      return {4, 5, 6, 7};  // +Z
    case 2:
      return {0, 1, 5, 4};  // -Y
    case 3:
      return {2, 3, 7, 6};  // +Y
    case 4:
      return {0, 4, 7, 3};  // -X
    case 5:
      return {1, 2, 6, 5};  // +X
    default:
      return {-1, -1, -1, -1};
  }
}

Vec3 cuboid_face_normal(int face)
{
  switch (face) {
    case 0:
      return Vec3{0.0, 0.0, -1.0};
    case 1:
      return Vec3{0.0, 0.0, 1.0};
    case 2:
      return Vec3{0.0, -1.0, 0.0};
    case 3:
      return Vec3{0.0, 1.0, 0.0};
    case 4:
      return Vec3{-1.0, 0.0, 0.0};
    case 5:
      return Vec3{1.0, 0.0, 0.0};
    default:
      return Vec3{0.0, 0.0, 1.0};
  }
}

std::array<std::pair<int, int>, kNumEdges> cuboid_edges()
{
  return {
    std::pair<int, int>{0, 1}, {1, 2}, {2, 3}, {3, 0},  // 底
    {4, 5}, {5, 6}, {6, 7}, {7, 4},                     // 顶
    {0, 4}, {1, 5}, {2, 6}, {3, 7},                     // 竖
  };
}

bool cuboid_corners_adjacent(int a, int b)
{
  if (a == b || a < 0 || b < 0 || a >= kNumCorners || b >= kNumCorners) {
    return false;
  }
  for (const auto & edge : cuboid_edges()) {
    if ((edge.first == a && edge.second == b) || (edge.first == b && edge.second == a)) {
      return true;
    }
  }
  return false;
}

bool cuboid_contains(const CuboidSpec & spec, const Vec3 & point_object, double margin)
{
  const double hx = 0.5 * spec.side_x + margin;
  const double hy = 0.5 * spec.side_y + margin;
  return std::abs(point_object.x()) <= hx && std::abs(point_object.y()) <= hy &&
         point_object.z() >= -margin && point_object.z() <= spec.side_z + margin;
}

double cuboid_distance_to_surface(const CuboidSpec & spec, const Vec3 & point_object)
{
  const double hx = 0.5 * spec.side_x;
  const double hy = 0.5 * spec.side_y;
  const double hz = 0.5 * spec.side_z;
  // 换到底面中心为原点的坐标系后再算到六个面的距离。
  const Vec3 local{point_object.x(), point_object.y(), point_object.z() - hz};
  const double dx = std::abs(local.x()) - hx;
  const double dy = std::abs(local.y()) - hy;
  const double dz = std::abs(local.z()) - hz;
  const double outside = std::sqrt(
    std::max(dx, 0.0) * std::max(dx, 0.0) + std::max(dy, 0.0) * std::max(dy, 0.0) +
    std::max(dz, 0.0) * std::max(dz, 0.0));
  // 在内部时取到最近面的距离。
  const double inside_distance = -std::max({dx, dy, dz});
  return outside > 0.0 ? outside : inside_distance;
}

double normalize_angle_rad(double angle_rad)
{
  if (!std::isfinite(angle_rad)) {
    return kNaN;
  }
  constexpr double kTwoPi = 2.0 * M_PI;
  double value = std::fmod(angle_rad + M_PI, kTwoPi);
  if (value < 0.0) {
    value += kTwoPi;
  }
  return value - M_PI;
}

std::array<double, 4> yaw_equivalents_rad(double yaw_rad)
{
  if (!std::isfinite(yaw_rad)) {
    return {kNaN, kNaN, kNaN, kNaN};
  }
  const double base = normalize_angle_rad(yaw_rad);
  std::array<double, 4> equivalents{
    normalize_angle_rad(base),
    normalize_angle_rad(base + 0.5 * M_PI),
    normalize_angle_rad(base + M_PI),
    normalize_angle_rad(base + 1.5 * M_PI),
  };
  std::sort(equivalents.begin(), equivalents.end());
  return equivalents;
}

double closest_yaw_equivalent(double yaw_rad, double reference_rad)
{
  const auto equivalents = yaw_equivalents_rad(yaw_rad);
  if (!std::isfinite(reference_rad) || !std::isfinite(equivalents[0])) {
    return kNaN;
  }
  double best = equivalents[0];
  double best_delta = std::abs(normalize_angle_rad(best - reference_rad));
  for (double candidate : equivalents) {
    const double delta = std::abs(normalize_angle_rad(candidate - reference_rad));
    if (delta < best_delta) {
      best_delta = delta;
      best = candidate;
    }
  }
  return best;
}

}  // namespace nvwa::geometry
