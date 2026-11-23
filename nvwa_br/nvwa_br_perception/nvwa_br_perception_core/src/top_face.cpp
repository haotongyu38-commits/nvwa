#include "nvwa_br_perception_core/top_face.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "nvwa_facts/geometry.hpp"

namespace nvwa::perception
{
namespace
{

common::Vec3 centroid_of(const std::vector<common::Vec3> & points)
{
  common::Vec3 sum{0.0, 0.0, 0.0};
  for (const common::Vec3 & point : points) {
    sum = sum + point;
  }
  return sum * (1.0 / static_cast<double>(points.size()));
}

std::vector<common::Vec3> vertical_band(
  const std::vector<common::Vec3> & points, double band_m)
{
  double z_max = std::numeric_limits<double>::lowest();
  for (const common::Vec3 & point : points) {
    z_max = std::max(z_max, point.z);
  }
  std::vector<common::Vec3> band;
  band.reserve(points.size());
  for (const common::Vec3 & point : points) {
    if (point.z >= z_max - band_m) {
      band.push_back(point);
    }
  }
  return band;
}

// 退化检查：共线点集（例如测试里一条直线上的点）也能"零残差"通过平面拟合，
// 但它不是一个面。投影到平面基后两个方向都要有实际跨度才算面。
bool spans_two_dimensions(const std::vector<common::Vec3> & points, const common::Vec3 & normal)
{
  const common::Vec3 pivot = normal.dot(normal) > 1e-12 ? normal : common::Vec3{0.0, 0.0, 1.0};
  common::Vec3 helper{1.0, 0.0, 0.0};
  if (std::fabs(pivot.x) > 0.9) {
    helper = common::Vec3{0.0, 1.0, 0.0};
  }
  common::Vec3 u = helper - pivot.scale(helper.dot(pivot));
  const double u_norm = std::sqrt(u.dot(u));
  if (!(u_norm > 1e-9)) {
    return false;
  }
  u = u * (1.0 / u_norm);
  const common::Vec3 v{
    pivot.y * u.z - pivot.z * u.y,
    pivot.z * u.x - pivot.x * u.z,
    pivot.x * u.y - pivot.y * u.x};

  double u_min = std::numeric_limits<double>::infinity(), u_max = -u_min;
  double v_min = u_min, v_max = -u_min;
  for (const common::Vec3 & point : points) {
    const double pu = point.dot(u);
    const double pv = point.dot(v);
    u_min = std::min(u_min, pu);
    u_max = std::max(u_max, pu);
    v_min = std::min(v_min, pv);
    v_max = std::max(v_max, pv);
  }
  // 1 cm：比任何真实件的边长小一个量级，只用来挡住"直线/单点"这种退化点集。
  return (u_max - u_min) > 0.01 && (v_max - v_min) > 0.01;
}

}  // namespace

TopFace select_top_face(
  const std::vector<common::Vec3> & points, const TopFaceConfig & config)
{
  TopFace face;
  if (points.size() < config.min_points) {
    face.reason = "NO_POINTS";
    return face;
  }

  // 第一步：整块点先做一次平面拟合。
  const std::pair<common::geometry::Plane, double> whole =
    common::geometry::fit_plane_pca(points);
  common::Vec3 normal = whole.first.normal;
  if (normal.z < 0.0) {
    normal = normal * -1.0;  // 法向统一翻到 +Z（"上"只认重力）
  }
  const double whole_rms = whole.second;

  const bool single_face =
    std::isfinite(whole_rms) && whole_rms <= config.single_face_rms_m;
  if (single_face) {
    // 就是一个面：整片都是顶面候选。倾斜多少都不截带。
    if (!(normal.z >= config.min_up_dot)) {
      // 法向接近水平 = 我们看到的是侧面/立面。绝不能当顶面用。
      face.reason = "TOP_FACE_UNOBSERVABLE";
      face.normal = normal;
      face.rms_m = whole_rms;
      return face;
    }
    if (!spans_two_dimensions(points, normal)) {
      // 零残差但只有一个方向 = 一条线，不是一个面。
      face.reason = "PLANE_DEGENERATE";
      face.normal = normal;
      face.rms_m = whole_rms;
      return face;
    }
    face.points = points;
    face.normal = normal;
    face.centroid = centroid_of(points);
    face.rms_m = whole_rms;
    face.used_full_plane = true;
    face.valid = true;
    face.reason = "OK";
    return face;
  }

  // 第二步：兜底。点集混了多个面（顶面 + 侧壁，或两个不同高度），
  // 退回竖直薄带 —— 这是旧行为，只在单面判定失败时使用。
  std::vector<common::Vec3> band = vertical_band(points, config.band_m);
  if (band.size() < config.min_band_points) {
    face.reason = "NO_POINTS";
    return face;
  }
  const std::pair<common::geometry::Plane, double> band_fit =
    common::geometry::fit_plane_pca(band);
  common::Vec3 band_normal = band_fit.first.normal;
  if (band_normal.z < 0.0) {
    band_normal = band_normal * -1.0;
  }
  if (!std::isfinite(band_fit.second)) {
    face.reason = "PLANE_DEGENERATE";
    return face;
  }
  if (!(band_normal.z >= config.min_up_dot)) {
    face.reason = "TOP_FACE_UNOBSERVABLE";
    face.normal = band_normal;
    face.rms_m = band_fit.second;
    return face;
  }
  face.points = std::move(band);
  face.normal = band_normal;
  face.centroid = centroid_of(face.points);
  face.rms_m = band_fit.second;
  face.used_full_plane = false;
  face.valid = true;
  face.reason = "OK";
  return face;
}

}  // namespace nvwa::perception
