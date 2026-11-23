// 棱角求交：从"面"恢复"角点"。
//
// 这是新工程相对 R7/R8 都要新增的一环。原因很简单：单面深度不足以重建全部角点，
// 但**三个相邻面**的交点就是角点的物理真值——它不依赖 PnP、不依赖对称性、
// 也不受关键点检测误差影响。代价是需要至少三个面各有一片内点。
//
// 数值纪律：
//   * 两个面接近平行时不做交线（方向向量会爆炸）；
//   * 三个面接近共轴时不做交点（解对噪声极敏感）；
//   * 交出来的角点如果离相机极远或落在相机后方，视为无效，不返回。
#pragma once

#include <optional>

#include "nvwa_geometry/camera_model.hpp"
#include "nvwa_geometry/plane_fitter.hpp"

namespace nvwa::geometry
{

struct Line {
  Vec3 origin = Vec3::Zero();
  Vec3 direction = Vec3{0.0, 0.0, 1.0};  // 单位向量
};

// 两平面交线。法向夹角正弦小于 min_sine 时返回 nullopt（近平行）。
std::optional<Line> intersect_planes(const Plane & a, const Plane & b, double min_sine = 0.05);

// 三平面交点（角点）。系数矩阵行列式过小返回 nullopt。
std::optional<Vec3> intersect_three_planes(
  const Plane & a, const Plane & b, const Plane & c, double min_determinant = 0.02);

// 两条异面直线的最近点（中点）。两条线最近距离超过 max_distance_m 时视为主张不一致。
std::optional<Vec3> closest_point_of_lines(
  const Line & a, const Line & b, double max_distance_m = 0.02);

// 直线与平面交点。线与平面近于平行时返回 nullopt。
std::optional<Vec3> intersect_line_plane(
  const Line & line, const Plane & plane, double min_cosine = 0.05);

// 相机射线与平面的交点（把 2D 观测投到已知平面上，用于"单面深度不足"时的角点估计）。
std::optional<Vec3> intersect_ray_plane(
  const CameraModel & camera, const Vec2 & pixel, const Plane & plane);

}  // namespace nvwa::geometry
