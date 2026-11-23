// 球拟合：五色石（V3 直径 207–213 mm，名义 210 mm）。
//
// 半径先验**不在**本文件硬编码 —— V3 数值的唯一来源是 field 配置（AGENTS.md 第 6 节）。
// 这里只接受一个 SpherePrior，由调用方从 field 配置填。
//
// 拟合分两步，和平面一样：
//   1. Kasa 代数拟合（线性最小二乘，闭式解，快）；
//   2. 几何精修（最小化 |p - c| - r，Kasa 在有遮挡/半球面时会有系统偏差）。
#pragma once

#include <cstddef>
#include <vector>

#include "nvwa_geometry/camera_model.hpp"

namespace nvwa::geometry
{

struct SpherePrior {
  double nominal_radius_m = kNaN;
  double min_radius_m = kNaN;
  double max_radius_m = kNaN;

  bool valid() const
  {
    return std::isfinite(min_radius_m) && std::isfinite(max_radius_m) && min_radius_m > 0.0 &&
           max_radius_m >= min_radius_m;
  }

  // V3 五色石：直径 207~213 mm -> 半径 103.5~106.5 mm，名义 105 mm。
  static SpherePrior stone_210mm()
  {
    return SpherePrior{0.105, 0.1035, 0.1065};
  }
};

bool radius_consistent(double radius_m, const SpherePrior & prior, double tolerance_m = 0.0);

struct SphereFit {
  Vec3 center = Vec3::Zero();
  double radius_m = kNaN;
  double rms_m = kNaN;
  int inliers = 0;
  std::size_t total = 0;
  bool ok = false;
};

struct SphereFitOptions {
  int refine_iterations = 12;
  double inlier_threshold_m = 0.010;
  std::size_t min_points = 12;
};

SphereFit fit_sphere_algebraic(const std::vector<Vec3> & points, std::size_t min_points = 4);

// 几何精修：Gauss-Newton on (center, radius)。
SphereFit refine_sphere(
  const std::vector<Vec3> & points, const SphereFit & initial, int iterations = 12);

// 推荐入口：代数拟合 -> 几何精修 -> 内点统计。
SphereFit fit_sphere(
  const std::vector<Vec3> & points, const SphereFitOptions & options = SphereFitOptions{});

// 球心到相机的距离（用于抓取可达性预判）。
double sphere_distance_to_camera(const SphereFit & sphere) {return sphere.center.norm();}

}  // namespace nvwa::geometry
