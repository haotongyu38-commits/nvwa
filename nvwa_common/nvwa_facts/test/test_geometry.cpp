// 几何层单测：最小外接矩形、平面/圆/球拟合、垂直度、Rodrigues 符号、体素降采样。
//
// 每条断言防的都是一次具体的现场事故：
// * 最小外接矩形用 PCA -> 45 度摆放的正方件被量成 495 mm（尺寸判类必错，件被判成"超尺寸"）；
// * 平面法向不统一朝上 -> 相邻两帧法向反号，塔顶翻转方案跟着 180 度翻转；
// * Rodrigues 轴符号写反 -> 翻转方案把目标色转到地下，视觉"确认翻好了"其实没有；
// * 单层塔报垂直度 0 -> 倾斜的塔被当成合格塔，继续往上叠必倒。
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "nvwa_facts/geometry.hpp"
#include "nvwa_facts/tf.hpp"

namespace geometry = nvwa::facts::geometry;

using nvwa::facts::Vec3;
using nvwa::facts::Z_AXIS;

namespace
{
constexpr double kPi = 3.14159265358979323846;

std::vector<geometry::Point2D> make_rectangle(double edge_x, double edge_y, double yaw)
{
  std::vector<geometry::Point2D> points;
  const int steps = 12;
  for (int row = 0; row <= steps; ++row) {
    for (int column = 0; column <= steps; ++column) {
      const double local_x = -edge_x / 2.0 + edge_x * static_cast<double>(column) / steps;
      const double local_y = -edge_y / 2.0 + edge_y * static_cast<double>(row) / steps;
      points.push_back({{
        local_x * std::cos(yaw) - local_y * std::sin(yaw),
        local_x * std::sin(yaw) + local_y * std::cos(yaw),
      }});
    }
  }
  return points;
}

std::vector<Vec3> make_plane_points(
  double z0, double half_size, int steps, double noise, unsigned int seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> distribution(0.0, noise);
  std::vector<Vec3> points;
  for (int row = 0; row <= steps; ++row) {
    for (int column = 0; column <= steps; ++column) {
      const double x = -half_size + 2.0 * half_size * static_cast<double>(column) / steps;
      const double y = -half_size + 2.0 * half_size * static_cast<double>(row) / steps;
      points.emplace_back(x, y, z0 + distribution(rng));
    }
  }
  return points;
}
}  // namespace

TEST(GeometryTest, MinimumAreaRectMeasuresRotatedSquare)
{
  // 45 度摆放的 350 件：最小外接矩形必须仍然是 350x350。
  // 若改用 PCA（两个特征值相等 -> 特征向量不唯一），会量成 350*(cos45+sin45)=495 mm，
  // 直接导致尺寸判类失败、件被判成"超尺寸/非法"。
  for (const double yaw_deg : {0.0, 15.0, 45.0, 70.0}) {
    const std::vector<geometry::Point2D> points =
      make_rectangle(0.350, 0.350, yaw_deg * kPi / 180.0);
    const geometry::MinAreaRect rect = geometry::minimum_area_rect(points);
    EXPECT_NEAR(rect.long_edge(), 0.350, 1e-6) << "yaw=" << yaw_deg;
    EXPECT_NEAR(rect.short_edge(), 0.350, 1e-6) << "yaw=" << yaw_deg;
    EXPECT_NEAR(rect.area, 0.1225, 1e-5) << "yaw=" << yaw_deg;
    EXPECT_NEAR(rect.center[0], 0.0, 1e-9);
    EXPECT_NEAR(rect.center[1], 0.0, 1e-9);
  }
}

TEST(GeometryTest, MinimumAreaRectRecoversLongAndShortEdge)
{
  // 350x200 的矩形（塔顶放在塔基上的俯视轮廓）：长边/短边必须分得清，
  // 否则"顶层宽度 0.20 还是 0.35"这个 8.1.6b 的层序判据无从谈起。
  const std::vector<geometry::Point2D> points = make_rectangle(0.350, 0.200, 30.0 * kPi / 180.0);
  const geometry::MinAreaRect rect = geometry::minimum_area_rect(points);
  EXPECT_NEAR(rect.long_edge(), 0.350, 1e-6);
  EXPECT_NEAR(rect.short_edge(), 0.200, 1e-6);
  // yaw 必须给出 30 度或与之相差 90 度的等价解（矩形有 2 重对称）。
  // 归一化到 [0,90) 后还要允许"取补"（长边可能沿另一个轴），再与 30 度比较。
  double folded = std::fmod(rect.yaw * 180.0 / kPi, 90.0);
  if (folded < 0.0) {
    folded += 90.0;
  }
  folded = std::min(folded, 90.0 - folded);
  EXPECT_NEAR(folded, 30.0, 1e-6);
}

TEST(GeometryTest, MinimumAreaRectOfDegenerateInputIsZeroArea)
{
  // 点共线（深度图里一条边只露出来一截很常见）：返回零面积，调用方应判 UNKNOWN，
  // 而不是拿一条线段的长度当"件的边长"。
  const std::vector<geometry::Point2D> line = {{{0.0, 0.0}}, {{0.1, 0.0}}, {{0.3, 0.0}}};
  const geometry::MinAreaRect rect = geometry::minimum_area_rect(line);
  EXPECT_DOUBLE_EQ(rect.area, 0.0);
  EXPECT_DOUBLE_EQ(rect.length, 0.3);
  EXPECT_DOUBLE_EQ(rect.width, 0.0);
  // 空输入也不能崩。
  const geometry::MinAreaRect empty = geometry::minimum_area_rect({});
  EXPECT_DOUBLE_EQ(empty.area, 0.0);
}

TEST(GeometryTest, ConvexHullKeepsOnlyBoundaryVertices)
{
  const std::vector<geometry::Point2D> points = make_rectangle(0.35, 0.20, 0.0);
  const std::vector<geometry::Point2D> hull = geometry::convex_hull_2d(points);
  // 13x13 的内部点必须被削掉，只剩 4 个角（每条边上共线的点也应被删掉）。
  EXPECT_EQ(hull.size(), 4U);
  // 重复点不能破坏凸包判据（深度图里完全重合的点很常见）。
  std::vector<geometry::Point2D> duplicated = points;
  duplicated.insert(duplicated.end(), points.begin(), points.end());
  EXPECT_EQ(geometry::convex_hull_2d(duplicated).size(), 4U);
}

TEST(GeometryTest, PlanePcaAlignsNormalWithGravity)
{
  const std::vector<Vec3> points = make_plane_points(0.5, 0.15, 10, 0.002, 7U);
  const std::pair<geometry::Plane, double> fit = geometry::fit_plane_pca(points);
  // 法向统一翻到 z>0：否则相邻两帧法向可能反号，塔顶翻转方案随之 180 度翻转。
  EXPECT_GT(fit.first.normal.dot(Z_AXIS), 0.999);
  EXPECT_NEAR(fit.first.offset, -0.5, 0.005);
  // RMS 应与注入的噪声同量级（0.002 m 的深度噪声）。
  EXPECT_LT(fit.second, 0.006);
  EXPECT_GT(fit.second, 0.0005);
  // 投影后的点必须落在平面上（距离 ~= 0）。
  const Vec3 projected = fit.first.project(Vec3(0.1, 0.1, 0.6));
  EXPECT_NEAR(fit.first.distance(projected), 0.0, 1e-9);
  // flip 只换朝向，不改平面。
  EXPECT_NEAR(fit.first.flip().offset, 0.5, 0.005);
}

TEST(GeometryTest, PlanePcaOfTooFewPointsIsFlagged)
{
  const std::pair<geometry::Plane, double> fit =
    geometry::fit_plane_pca({Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0)});
  // 残差为 inf 时任何 rms 门限都必然失败 -> 算子给 UNKNOWN，而不是给出一个编出来的平面。
  EXPECT_FALSE(std::isfinite(fit.second));
}

TEST(GeometryTest, PlaneRansacIgnoresOutliers)
{
  // 80% 平面点 + 20% 离群点（夹爪、邻件、地面碎点）。
  // 不用 RANSAC 而直接最小二乘，这 20% 足以把法向拉偏 1-2 度、offset 拉偏几 cm，
  // 表现是"平面 RMS 合格但顶面高度整体偏了"，然后叠层一直差 20 mm。
  std::vector<Vec3> points = make_plane_points(0.5, 0.15, 12, 0.002, 11U);
  std::mt19937 rng(23U);
  std::uniform_real_distribution<double> x_distribution(-0.15, 0.15);
  std::uniform_real_distribution<double> z_distribution(0.55, 0.80);
  const std::size_t plane_count = points.size();
  for (std::size_t index = 0; index < plane_count / 4; ++index) {
    points.emplace_back(x_distribution(rng), x_distribution(rng), z_distribution(rng));
  }

  const geometry::PlaneFit fit = geometry::fit_plane_ransac(
    points, 0.005, 200, Z_AXIS, 25.0, 0.15, 20261109U);
  ASSERT_TRUE(fit.plane.has_value());
  EXPECT_GT(fit.plane->normal.dot(Z_AXIS), 0.99);
  EXPECT_NEAR(fit.plane->offset, -0.5, 0.01);
  EXPECT_LT(fit.rms, 0.006);
  // 内点掩码必须只圈住平面上的点（这也是"返回掩码"而不是"返回内点数"的理由）。
  // 5 mm 门限对 2 mm 噪声是 2.5 sigma，约 1-2% 的平面点会落在门外，因此留 5% 余量。
  std::size_t inliers = 0;
  for (const std::uint8_t flag : fit.inliers) {
    inliers += flag;
  }
  EXPECT_GE(static_cast<double>(inliers), static_cast<double>(plane_count) * 0.95);
  EXPECT_LT(inliers, points.size());
}

TEST(GeometryTest, PlaneRansacReportsNoSolutionForNoise)
{
  std::mt19937 rng(5U);
  std::uniform_real_distribution<double> distribution(-1.0, 1.0);
  std::vector<Vec3> points;
  for (int index = 0; index < 200; ++index) {
    points.emplace_back(distribution(rng), distribution(rng), distribution(rng));
  }
  // 门限压到 0.1 mm：随机点云里不可能有 3 个共面到这种程度的内点。
  const geometry::PlaneFit fit = geometry::fit_plane_ransac(
    points, 1e-4, 100, Z_AXIS, 25.0, 0.15, 20261109U);
  EXPECT_FALSE(fit.plane.has_value());
  EXPECT_FALSE(std::isfinite(fit.rms));
  // 没有解时掩码必须全是 0（调用方据此判 UNKNOWN，而不是"内点数 0 但有个平面"）。
  for (const std::uint8_t flag : fit.inliers) {
    EXPECT_EQ(flag, 0U);
  }
}

TEST(GeometryTest, CircleRansacRecoversHoleRadius)
{
  // 中央基座座孔：直径 180 -> 半径 0.090（术语 20）。半径先验让"座沿外侧的环面点"
  // 无法冒充孔口，否则对中会偏 45 mm，球会滚到环面上再掉下去。
  std::mt19937 rng(31U);
  std::normal_distribution<double> noise(0.0, 0.001);
  std::vector<Vec3> points;
  const int count = 240;
  for (int index = 0; index < count; ++index) {
    const double angle = 2.0 * kPi * static_cast<double>(index) / count;
    const double radius = 0.090 + noise(rng);
    points.emplace_back(radius * std::cos(angle), radius * std::sin(angle), 0.5);
  }
  // 25% 离群点：座沿、地面、夹爪。
  std::uniform_real_distribution<double> spread(-0.2, 0.2);
  for (int index = 0; index < count / 3; ++index) {
    points.emplace_back(spread(rng), spread(rng), 0.52);
  }

  const geometry::CircleFit fit =
    geometry::fit_circle_ransac(points, 0.090, 0.002, 0.004, 400, 0.30, 20261109U);
  ASSERT_TRUE(fit.circle.has_value());
  EXPECT_NEAR(fit.circle->radius, 0.090, 0.003);
  EXPECT_NEAR(fit.circle->center.x, 0.0, 0.003);
  EXPECT_NEAR(fit.circle->center.y, 0.0, 0.003);
  EXPECT_NEAR(fit.circle->center.z, 0.5, 1e-9);
  EXPECT_LT(fit.circle->rms, 0.003);
}

TEST(GeometryTest, CircleFitRejectsCollinearPoints)
{
  // 三点共线时圆不存在。返回空（Python 版抛 LinAlgError），调用方必须给 UNKNOWN，
  // 而不是拿到一个圆心在几米外的"圆"。
  const std::vector<Vec3> collinear{
    Vec3(0.0, 0.0, 0.5), Vec3(0.1, 0.0, 0.5), Vec3(0.2, 0.0, 0.5)};
  EXPECT_FALSE(geometry::fit_circle_2d(collinear).has_value());
  EXPECT_FALSE(geometry::fit_circle_2d({Vec3(0.0, 0.0, 0.0)}).has_value());
}

TEST(GeometryTest, SphereRansacRecoversStoneDiameter)
{
  // 五色石：直径 200 -> 半径 0.100（术语 14）。座沿/支架/地面点必须靠 RANSAC 挡掉，
  // 因为 inlier_ratio 只是**事后**统计，救不回被拉偏的球心。
  std::mt19937 rng(41U);
  std::normal_distribution<double> gaussian(0.0, 1.0);
  std::normal_distribution<double> noise(0.0, 0.001);
  const Vec3 truth(0.10, 0.20, 0.50);
  const double truth_radius = 0.100;
  std::vector<Vec3> points;
  const int count = 400;
  for (int index = 0; index < count; ++index) {
    Vec3 direction(gaussian(rng), gaussian(rng), gaussian(rng));
    direction = direction.normalized();
    const double radius = truth_radius + noise(rng);
    points.push_back(truth + direction * radius);
  }
  std::uniform_real_distribution<double> spread(-0.25, 0.25);
  for (int index = 0; index < count / 4; ++index) {
    points.emplace_back(spread(rng), 0.2 + spread(rng), 0.5 + spread(rng));
  }

  const geometry::SphereFit fit =
    geometry::fit_sphere_ransac(points, 0.100, 0.003, 400, 0.60, 20261109U);
  ASSERT_TRUE(fit.sphere.has_value());
  EXPECT_NEAR(fit.sphere->radius, truth_radius, 0.004);
  EXPECT_NEAR(fit.sphere->center.x, truth.x, 0.004);
  EXPECT_NEAR(fit.sphere->center.y, truth.y, 0.004);
  EXPECT_NEAR(fit.sphere->center.z, truth.z, 0.004);
  EXPECT_GT(fit.sphere->inlier_ratio, 0.6);
  EXPECT_LT(fit.sphere->rms, 0.004);
}

TEST(GeometryTest, VerticalityIsZeroForAlignedLayersAndFlaggedForSingleLayer)
{
  // 三层塔的各层中心（350/350/200）：竖直时垂直度必须 ~0。
  const std::vector<Vec3> upright{
    Vec3(0.0, 0.0, 0.175), Vec3(0.0, 0.0, 0.525), Vec3(0.0, 0.0, 0.800)};
  EXPECT_NEAR(geometry::verticality_deg(upright), 0.0, 1e-9);

  // 顶层偏 50 mm：atan(0.05/0.625) ~= 4.58 度，远超 3 度门限（3.5.2 的"不得继续叠"）。
  const std::vector<Vec3> leaning{
    Vec3(0.0, 0.0, 0.175), Vec3(0.0, 0.0, 0.525), Vec3(0.05, 0.0, 0.800)};
  const double angle = geometry::verticality_deg(leaning);
  EXPECT_GT(angle, 3.0);
  EXPECT_LT(angle, 6.0);

  // 单层：测不出塔轴。返回 0 只是占位，调用方必须把 verticality_valid 置 false，
  // **不能把"测不出"报成"很直"**。
  EXPECT_DOUBLE_EQ(geometry::verticality_deg({Vec3(0.0, 0.0, 0.175)}), 0.0);
  EXPECT_DOUBLE_EQ(geometry::verticality_deg({}), 0.0);
}

TEST(GeometryTest, FitLineIsScaleFreeAndPointsUpward)
{
  // 两点必共线是"伪垂直"的来源：这里断言方向统一朝 z>0，且夹角判据可复现。
  const std::vector<Vec3> points{Vec3(0.0, 0.0, 0.0), Vec3(0.02, 0.0, 0.70)};
  const geometry::Line3D line = geometry::fit_line_3d(points);
  EXPECT_GT(line.direction.z, 0.0);
  EXPECT_NEAR(line.direction.norm(), 1.0, 1e-9);
  // 方向反过来喂进去，结果必须一致（否则相邻两帧夹角会跳变成 180 度）。
  const std::vector<Vec3> reversed{points[1], points[0]};
  EXPECT_GT(geometry::fit_line_3d(reversed).direction.z, 0.0);
}

TEST(GeometryTest, RotateAboutAxisPinsFlipSign)
{
  // 这是"翻转方案的旋转轴符号"专门的自检：
  // 纯色面法向 n 水平（垂直于 Z）时，k = n x Z 使 +90 度把 n 转到 +Z；
  // 若误写成 k = Z x n，同样 +90 度会把目标色转到**地下**，肉眼完全看不出差别。
  const Vec3 normal(1.0, 0.0, 0.0);
  const Vec3 rotate_up = geometry::rotate_about_axis(normal, normal.cross(Z_AXIS), 90.0);
  EXPECT_NEAR(rotate_up.x, 0.0, 1e-12);
  EXPECT_NEAR(rotate_up.y, 0.0, 1e-12);
  EXPECT_NEAR(rotate_up.z, 1.0, 1e-12);

  const Vec3 rotate_down = geometry::rotate_about_axis(normal, Z_AXIS.cross(normal), 90.0);
  EXPECT_NEAR(rotate_down.z, -1.0, 1e-12);

  // 任意水平方向都成立（塔顶四个侧面都有可能朝上）。
  for (const double yaw_deg : {20.0, 135.0, 250.0}) {
    const double yaw = yaw_deg * kPi / 180.0;
    const Vec3 direction(std::cos(yaw), std::sin(yaw), 0.0);
    const Vec3 rotated = geometry::rotate_about_axis(direction, direction.cross(Z_AXIS), 90.0);
    EXPECT_NEAR(rotated.dot(Z_AXIS), 1.0, 1e-12) << "yaw=" << yaw_deg;
  }

  // 旋转轴退化（单位向量长度为 0）时返回原向量，而不是 NaN。
  const Vec3 degenerate = geometry::rotate_about_axis(normal, Vec3(0.0, 0.0, 0.0), 90.0);
  EXPECT_EQ(degenerate.x, normal.x);
}

TEST(GeometryTest, VoxelDownsampleAveragesPerVoxelAndKeepsOrder)
{
  // 体素降采样只在已裁剪的 ROI 上用。顺序必须稳定：同一份点集两次调用给出同一序列，
  // 否则"取第 i 个体素"的下游行为会漂移。
  const std::vector<Vec3> points{
    Vec3(0.001, 0.0, 0.0), Vec3(0.002, 0.0, 0.0), Vec3(0.021, 0.0, 0.0), Vec3(0.0, 0.0, 0.0)};
  const std::vector<Vec3> downsampled = geometry::voxel_downsample(points, 0.01);
  ASSERT_EQ(downsampled.size(), 2U);
  // 第一个体素包含 (0.001, 0.002, 0.0) 三个点 -> 均值 0.001；第二个体素只有 0.021。
  EXPECT_NEAR(downsampled[0].x, 0.001, 1e-12);
  EXPECT_NEAR(downsampled[1].x, 0.021, 1e-12);
  // 体素尺寸非正时原样返回（调用方漏配参数不应导致所有点消失）。
  EXPECT_EQ(geometry::voxel_downsample(points, 0.0).size(), points.size());
}

TEST(GeometryTest, NearestRotationIsOrthonormalWithPositiveDeterminant)
{
  // 标定里"多帧旋转求和后投影回最近的旋转矩阵"用的就是这个。若不正交化，
  // 每天跑一次标定都会引入一点尺度误差；若 det=-1，位姿会变成镜像解（手性反了）。
  nvwa::facts::Matrix3 first{{
    {1.0, 0.0, 0.0},
    {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0},
  }};
  const nvwa::facts::Matrix3 second = nvwa::facts::tf::Transform::from_rpy(
    Vec3(0.0, 0.0, 0.0), 0.0, 0.0, 0.3).rotation;
  nvwa::facts::Matrix3 sum{};
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      sum[row][column] = first[row][column] + 0.35 * second[row][column];
    }
  }
  const nvwa::facts::Matrix3 rotation = geometry::nearest_rotation(sum);
  // R^T R = I
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      double value = 0.0;
      for (std::size_t k = 0; k < 3; ++k) {
        value += rotation[k][row] * rotation[k][column];
      }
      EXPECT_NEAR(value, (row == column) ? 1.0 : 0.0, 1e-9);
    }
  }
  EXPECT_NEAR(geometry::determinant(rotation), 1.0, 1e-9);
}
