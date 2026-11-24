// 几何原语：凸包、最小面积矩形、平面/圆/球拟合与 RANSAC、垂直度、翻转旋转。
//
// 为什么不用 PCL / Open3D 顶替
// ---------------------------
// 本包的调用语境是 **ROI 内的少量点**（3-10 k），不是整幅点云。手写实现有三个好处：
// 1. 每个函数的残差定义、内点阈值、退化行为都**可读可测**，赛后能解释"为什么这次判 FALSE"；
// 2. 不引入重依赖（机器人上装 PCL 编译链很痛），部署包体积小；
// 3. 单测可以喂人造几何，精确验证"给定 2 mm 噪声能否解出 350 mm 边长"。
//
// 与 PCL 的对应关系（便于对照论文/教材）：
//   平面：SACMODEL_PERPENDICULAR_PLANE（法向受重力约束） -> fit_plane_ransac
//   圆  ：SACMODEL_CIRCLE2D                            -> fit_circle_ransac
//   球  ：SACMODEL_SPHERE                              -> fit_sphere_ransac
//   降采样：VoxelGrid                                   -> voxel_downsample
//
// RANSAC 的三条工程约定
// --------------------
// 1. **固定随机种子**：同一份 bag 每次重跑结果一致，否则"昨天能过今天不过"无法调试。
//    C++ 侧用 std::mt19937(seed)，序列与 Python 的 random.Random 不同（两侧各自可复现，
//    但**不保证同一次抽样相同**），因此单测只断言统计/几何结论，不断言具体内点下标。
// 2. **必须给先验**：球的半径、平面的法向、圆的半径都有规则依据（术语 13/20），
//    把先验作为采样条件可以把迭代数压到几十次（而不是上千次）。
// 3. **返回内点掩码**：只报内点数量和参数不够，后续要用内点**重拟合**，
//    否则离群点仍会拉偏结果。
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "nvwa_facts/types.hpp"

namespace nvwa::facts
{
namespace geometry
{
using Point2D = std::array<double, 2>;

inline constexpr unsigned int DEFAULT_SEED = 20261109U;

// ---------------------------------------------------------------------------
// 2D 轮廓工具
// ---------------------------------------------------------------------------
std::vector<Point2D> convex_hull_2d(const std::vector<Point2D> & points);

struct MinAreaRect {
  Point2D center{{0.0, 0.0}};
  double length = 0.0;
  double width = 0.0;
  double yaw = 0.0;
  double area = 0.0;

  double long_edge() const;
  double short_edge() const;
};

MinAreaRect minimum_area_rect(const std::vector<Point2D> & points);

// ---------------------------------------------------------------------------
// 3D 平面
// ---------------------------------------------------------------------------
struct Plane {
  Vec3 normal{0.0, 0.0, 1.0};
  double offset = 0.0;

  double distance(const Vec3 & point) const;
  Vec3 project(const Vec3 & point) const;
  Plane flip() const;
};

std::pair<Plane, double> fit_plane_pca(const std::vector<Vec3> & points);

struct PlaneFit {
  std::optional<Plane> plane;
  std::vector<std::uint8_t> inliers;
  double rms = 0.0;
};

PlaneFit fit_plane_ransac(
  const std::vector<Vec3> & points, double distance_threshold, int max_iterations = 120,
  std::optional<Vec3> normal_hint = std::nullopt, double max_angle_deg = 25.0,
  double min_inlier_ratio = 0.15, unsigned int seed = DEFAULT_SEED);

// ---------------------------------------------------------------------------
// 圆（座孔）与球（五色石）
// ---------------------------------------------------------------------------
struct Circle2D {
  Vec3 center;
  double radius = 0.0;
  double rms = 0.0;
};

std::optional<Circle2D> fit_circle_2d(const std::vector<Vec3> & points);

struct CircleFit {
  std::optional<Circle2D> circle;
  std::vector<std::uint8_t> inliers;
};

CircleFit fit_circle_ransac(
  const std::vector<Vec3> & points, double radius_prior, double radius_tolerance,
  double distance_threshold, int max_iterations = 200, double min_inlier_ratio = 0.30,
  unsigned int seed = DEFAULT_SEED);

struct Sphere {
  Vec3 center;
  double radius = 0.0;
  double inlier_ratio = 0.0;
  double rms = 0.0;
};

struct SphereSolution {
  Vec3 center;
  double radius = 0.0;
  double rms = 0.0;
};

std::optional<SphereSolution> fit_sphere_lsq(const std::vector<Vec3> & points);

struct SphereFit {
  std::optional<Sphere> sphere;
  std::vector<std::uint8_t> inliers;
};

SphereFit fit_sphere_ransac(
  const std::vector<Vec3> & points, double radius_prior, double radius_tolerance,
  int max_iterations = 200, double min_inlier_ratio = 0.60, unsigned int seed = DEFAULT_SEED);

// ---------------------------------------------------------------------------
// 直线（垂直度）
// ---------------------------------------------------------------------------
struct Line3D {
  Vec3 point;
  Vec3 direction;
};

Line3D fit_line_3d(const std::vector<Vec3> & points);

double verticality_deg(const std::vector<Vec3> & points);

// ---------------------------------------------------------------------------
// 旋转与降采样
// ---------------------------------------------------------------------------
Vec3 rotate_about_axis(const Vec3 & vector, const Vec3 & axis, double angle_deg);

std::vector<Vec3> voxel_downsample(const std::vector<Vec3> & points, double size);

// ---------------------------------------------------------------------------
// 3x3 线性代数工具（geometry 与 calibration 共用，避免各写一套）
// ---------------------------------------------------------------------------
void symmetric_eigen_3x3(const Matrix3 & matrix, std::array<double, 3> * values, Matrix3 * vectors);

Matrix3 nearest_rotation(const Matrix3 & matrix);

double determinant(const Matrix3 & matrix);
}  // namespace geometry
}  // namespace nvwa::facts
