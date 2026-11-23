// 平面拟合：点云棱角配准的第一步。
//
// 为什么不用"取最大平面"那种做法：Azure Kinect 的深色方块在斜视角下只有一两个面
// 有足够点，而且边缘有 1–2 cm 的"飞点环"。所以这里给两条路：
//   * fit_plane_lsq   —— 干净子集上的最小二乘（快、准、被离群点带偏）；
//   * fit_plane_ransac —— 带内点率与残差的 RANSAC（慢一点，但能顶住飞点）。
// 调用方应先 RANSAC 找主平面，再用内点做 LSQ 精修（见 fit_plane_robust）。
#pragma once

#include <cstddef>
#include <vector>

#include "nvwa_geometry/camera_model.hpp"

namespace nvwa::geometry
{

struct Plane {
  Vec3 normal = Vec3{0.0, 0.0, 1.0};
  double offset = 0.0;  // 平面方程 n·x + offset = 0
  bool valid = false;

  double signed_distance(const Vec3 & point) const { return normal.dot(point) + offset; }
  Vec3 project(const Vec3 & point) const { return point - signed_distance(point) * normal; }

  // 把法向翻到"背离相机"（n·(0,0,1) > 0），便于跨帧比较。
  Plane oriented_towards_camera_z() const;
};

struct PlaneFitStats {
  double rms_m = kNaN;
  double inlier_ratio = 0.0;
  int inliers = 0;
  std::size_t total = 0;
  bool ok = false;
};

struct PlaneFit {
  Plane plane;
  PlaneFitStats stats;
};

struct PlaneRansacOptions {
  double inlier_threshold_m = 0.008;
  int max_iterations = 200;
  unsigned int seed = 7u;
  double min_inlier_ratio = 0.30;
  std::size_t min_points = 3;
};

PlaneFit fit_plane_lsq(const std::vector<Vec3> & points);
PlaneFit fit_plane_ransac(const std::vector<Vec3> & points, const PlaneRansacOptions & options);

// 推荐入口：RANSAC 找主平面 -> 内点 LSQ 精修 -> 重新统计内点。
PlaneFit fit_plane_robust(const std::vector<Vec3> & points, const PlaneRansacOptions & options);

// 两个平面夹角（度）。用于"正交性"检查：塔块的相邻面应当接近 90°。
double angle_between_planes_deg(const Plane & a, const Plane & b);

// 平面是否接近正交（用于把点云分到不同面）。
bool planes_orthogonal(const Plane & a, const Plane & b, double tolerance_deg = 8.0);

}  // namespace nvwa::geometry
