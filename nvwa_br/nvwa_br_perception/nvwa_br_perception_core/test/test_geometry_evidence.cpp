// 几何证据层测试：钉住"只报观测到的东西"。
//
// 这里的每个用例都在回答同一个问题：
// **这份几何结论里，有哪些是量出来的，哪些是猜的？**
// 猜的部分必须能被下游识别并拒收，否则"单面可见"就会变成"完整的六自由度位姿"。
#include <algorithm>
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "nvwa_br_perception_core/geometry_evidence.hpp"

namespace
{

using nvwa::perception::EvidenceConfig;
using nvwa::perception::FaceCount;
using nvwa::perception::GeometryEvidence;
using nvwa::perception::PlaneEvidence;
using nvwa::perception::SizeEvidence;
using nvwa::perception::analyze_geometry_evidence;

// 在给定平面上铺一片点阵（模拟深度图反投影出的可见面）。
// plane_point(u, v) 返回该面参数坐标对应的三维点。
template<typename Fn>
std::vector<nvwa::facts::Vec3> patch(double a0, double a1, double b0, double b1,
  double step, Fn plane_point)
{
  std::vector<nvwa::facts::Vec3> points;
  for (double a = a0; a <= a1 + 1e-9; a += step) {
    for (double b = b0; b <= b1 + 1e-9; b += step) {
      points.push_back(plane_point(a, b));
    }
  }
  return points;
}

// 正对相机的一个面：z = const。
std::vector<nvwa::facts::Vec3> front_face(double z, double width, double height)
{
  return patch(
    -width / 2.0, width / 2.0, -height / 2.0, height / 2.0, 0.005,
    [z](double x, double y) { return nvwa::facts::Vec3(x, y, z); });
}

// 侧面：x = const，法向沿 X，与正对面正交。
std::vector<nvwa::facts::Vec3> side_face(double x, double y0, double y1, double z0,
  double z1)
{
  return patch(
    y0, y1, z0, z1, 0.005,
    [x](double y, double z) { return nvwa::facts::Vec3(x, y, z); });
}

}  // namespace

// ---------------------------------------------------------------------------
// RANSAC 必须把稀疏噪声排除在外：噪声点不能把平面的残差拉大，
// 也不能因为"点够多"就拼出第二个平面。
// ---------------------------------------------------------------------------
TEST(GeometryEvidence, PlaneRansacRejectsSparseNoise)
{
  std::vector<nvwa::facts::Vec3> points = front_face(0.60, 0.35, 0.20);
  const std::size_t clean = points.size();
  // 加 300 个均匀分布在 0.4~0.9 m 立方体里的噪声点。
  std::uint32_t state = 20240101u;
  auto rnd = [&state]() {
      state = state * 1664525u + 1013904223u;
      return static_cast<double>(state >> 8) / static_cast<double>(1u << 24);
    };
  for (int i = 0; i < 300; ++i) {
    points.push_back(nvwa::facts::Vec3(
      0.3 * (rnd() - 0.5) + 0.0, 0.3 * (rnd() - 0.5), 0.4 + 0.5 * rnd()));
  }

  const GeometryEvidence evidence = analyze_geometry_evidence(points);

  ASSERT_EQ(evidence.planes.size(), 1U) << "噪声又被凑成了一个平面";
  // 噪声点可能恰好落在 8 mm 带内（这是正常物理现象，不是缺陷），
  // 所以这里断言的是**带边界**而不是精确相等：平面点一个都不能丢，
  // 而混进来的噪声必须是极少数（<2%），否则说明阈值宽到把背景也当成了面。
  const std::size_t noise_leak = evidence.planes[0].inlier_count - clean;
  EXPECT_LE(noise_leak, clean / 50) << "混进平面的噪声点太多：" << noise_leak;
  EXPECT_GT(evidence.planes[0].inlier_ratio, 0.85);
  EXPECT_LT(evidence.planes[0].rms_error_m, 0.002);
  EXPECT_EQ(evidence.status, "SINGLE_FACE_ONLY");
  // 平面法向应当接近 -Z（翻向相机侧）。
  EXPECT_GT(std::fabs(evidence.planes[0].normal.z), 0.99);
}

// ---------------------------------------------------------------------------
// 两个互相正交的面 = 真正的立体证据。这是"形似方块"最直接的判据。
// ---------------------------------------------------------------------------
TEST(GeometryEvidence, AdjacentPlanesRequireGeometricConsistency)
{
  std::vector<nvwa::facts::Vec3> points = front_face(0.60, 0.35, 0.20);
  const auto side = side_face(0.06, -0.10, 0.10, 0.60, 0.80);
  points.insert(points.end(), side.begin(), side.end());

  const GeometryEvidence evidence = analyze_geometry_evidence(points);

  EXPECT_EQ(evidence.planes.size(), 2U);
  EXPECT_EQ(evidence.face_count, FaceCount::TWO);
  EXPECT_EQ(evidence.orthogonal_pairs, 1);
  EXPECT_EQ(evidence.status, "OK");
  EXPECT_EQ(evidence.size_evidence, SizeEvidence::MEASURED);
  // 正对面的两条实测边必须是 350 / 200 mm 量级。
  EXPECT_NEAR(evidence.measured_long_m, 0.350, 0.012);
  EXPECT_NEAR(evidence.measured_short_m, 0.200, 0.012);
  EXPECT_TRUE(evidence.matches_long_350);
  EXPECT_TRUE(evidence.matches_short_200);
}

// ---------------------------------------------------------------------------
// **单面不许凭空长出被遮挡的棱线/背面。**
// 这是本任务最容易被"做得好看"破坏的一条：画个完整立方体当然更像识别成功。
// ---------------------------------------------------------------------------
TEST(GeometryEvidence, SingleFaceDoesNotInventHiddenEdges)
{
  const GeometryEvidence evidence = analyze_geometry_evidence(front_face(0.60, 0.350, 0.200));

  EXPECT_EQ(evidence.status, "SINGLE_FACE_ONLY");
  EXPECT_EQ(evidence.planes.size(), 1U) << "从单面里还长出了第二个面";
  // 只有面内两条边可测。
  EXPECT_EQ(evidence.size_evidence, SizeEvidence::PARTIAL);
  // 第三维（高度/深度）**没有**观测支持，不许推断。
  EXPECT_FALSE(evidence.has_inference);
  EXPECT_FALSE(std::isfinite(evidence.inferred_height_m))
    << "单面情况下不该给出任何推断尺寸";
  // 但面内两条边确实可以测出来 —— 这才叫"部分可观测"。
  EXPECT_NEAR(evidence.measured_long_m, 0.350, 0.012);
  EXPECT_NEAR(evidence.measured_short_m, 0.200, 0.012);
}

// ---------------------------------------------------------------------------
// 实测边和推断边不能混：单面时 size_evidence 必须是 PARTIAL 而不是 MEASURED。
// ---------------------------------------------------------------------------
TEST(GeometryEvidence, MeasuredEdgesAreNotInferredEdges)
{
  const GeometryEvidence single = analyze_geometry_evidence(front_face(0.60, 0.350, 0.200));
  EXPECT_NE(single.size_evidence, SizeEvidence::MEASURED);
  EXPECT_EQ(single.size_evidence, SizeEvidence::PARTIAL);

  std::vector<nvwa::facts::Vec3> two = front_face(0.60, 0.350, 0.200);
  const auto side = side_face(0.06, -0.10, 0.10, 0.60, 0.80);
  two.insert(two.end(), side.begin(), side.end());
  const GeometryEvidence multi = analyze_geometry_evidence(two);
  EXPECT_EQ(multi.size_evidence, SizeEvidence::MEASURED);
}

// ---------------------------------------------------------------------------
// 尺寸不符就不是比赛标准件。**不许为了让测试通过而放宽容差。**
// ---------------------------------------------------------------------------
TEST(GeometryEvidence, NonStandardSizeDoesNotMatchCompetitionRules)
{
  const GeometryEvidence evidence = analyze_geometry_evidence(front_face(0.60, 0.500, 0.120));

  EXPECT_EQ(evidence.status, "SINGLE_FACE_ONLY");
  EXPECT_NEAR(evidence.measured_long_m, 0.500, 0.012);
  EXPECT_NEAR(evidence.measured_short_m, 0.120, 0.012);
  EXPECT_FALSE(evidence.matches_long_350) << "500 mm 被判成了 350 mm 标准件";
  EXPECT_FALSE(evidence.matches_short_200) << "120 mm 被判成了 200 mm 标准件";
}

// ---------------------------------------------------------------------------
// 点太少时不许硬拟合。
// ---------------------------------------------------------------------------
TEST(GeometryEvidence, TooFewPointsIsInsufficientDepth)
{
  std::vector<nvwa::facts::Vec3> points;
  for (int i = 0; i < 30; ++i) {
    points.push_back(nvwa::facts::Vec3(0.001 * i, 0.0, 0.6));
  }
  const GeometryEvidence evidence = analyze_geometry_evidence(points);

  EXPECT_EQ(evidence.status, "INSUFFICIENT_DEPTH");
  EXPECT_TRUE(evidence.planes.empty());
  EXPECT_FALSE(evidence.matches_long_350);
  EXPECT_FALSE(evidence.matches_short_200);
}

// ---------------------------------------------------------------------------
// 两个平行的面（而不是正交面）不是立体件证据：典型的"件 + 后面的同色背景板"。
// ---------------------------------------------------------------------------
TEST(GeometryEvidence, ParallelPlanesAreNotCubicEvidence)
{
  std::vector<nvwa::facts::Vec3> points = front_face(0.60, 0.350, 0.200);
  const auto behind = front_face(0.75, 0.250, 0.150);
  points.insert(points.end(), behind.begin(), behind.end());

  const GeometryEvidence evidence = analyze_geometry_evidence(points);

  ASSERT_EQ(evidence.planes.size(), 2U);
  EXPECT_EQ(evidence.orthogonal_pairs, 0);
  EXPECT_EQ(evidence.status, "DEGENERATE");
  EXPECT_FALSE(evidence.usable()) << "两个平行面被当成了立体证据";
  EXPECT_EQ(evidence.size_evidence, SizeEvidence::NONE);
}

// ---------------------------------------------------------------------------
// 空输入不许崩，也不许给出一份"看起来 OK"的结论。
// ---------------------------------------------------------------------------
// 长短边必须来自**同一个面**，不能跨面拼。
//
// 反例（真实现象）：分别对全部面取"最大长边"和"最大短边"，两者可能来自不同平面，
// 拼出一个现实中不存在的尺寸组合 —— 而这种组合有可能恰好落进 350/200 容差，
// 把一个非标准件判成标准件。这是最难查的一类"看起来成功但结论错误"。
//
// 这里不依赖"平面检测一定能分出几个面"，直接校验不变量：
// measured_* 必须等于 measured_plane_index 指向的那个面的实测长短边。
TEST(GeometryEvidence, DimensionsComeFromOneFaceNotMixed)
{
  std::vector<nvwa::facts::Vec3> points = front_face(0.90, 0.35, 0.25);
  const std::vector<nvwa::facts::Vec3> side =
    side_face(0.175, -0.20, 0.20, 0.90 - 0.075, 0.90 + 0.075);
  points.insert(points.end(), side.begin(), side.end());

  const GeometryEvidence evidence = analyze_geometry_evidence(points);
  ASSERT_TRUE(std::isfinite(evidence.measured_long_m)) << evidence.status;
  ASSERT_TRUE(std::isfinite(evidence.measured_short_m)) << evidence.status;
  ASSERT_GE(evidence.measured_plane_index, 0);
  ASSERT_LT(static_cast<std::size_t>(evidence.measured_plane_index), evidence.planes.size());

  // 不变量：两个尺寸同时来自同一个面。
  const PlaneEvidence & used =
    evidence.planes[static_cast<std::size_t>(evidence.measured_plane_index)];
  EXPECT_NEAR(evidence.measured_long_m, used.long_edge_m, 1e-9)
    << "长边不是取自 measured_plane_index 指向的面";
  EXPECT_NEAR(evidence.measured_short_m, used.short_edge_m, 1e-9)
    << "短边不是取自 measured_plane_index 指向的面";

  // 且不能是"跨面各取最大"的结果（除非它本来就与单面一致）。
  double max_long = -1.0, max_short = -1.0;
  for (const PlaneEvidence & plane : evidence.planes) {
    if (!std::isfinite(plane.long_edge_m) || !std::isfinite(plane.short_edge_m) ||
        plane.inlier_ratio < 0.0) {
      continue;
    }
    max_long = std::max(max_long, plane.long_edge_m);
    max_short = std::max(max_short, plane.short_edge_m);
  }
  const bool mixed = std::fabs(evidence.measured_long_m - max_long) < 1e-9 &&
    std::fabs(evidence.measured_short_m - max_short) < 1e-9 &&
    max_long > 0.0 && max_short > 0.0;
  if (mixed) {
    // 允许，但只有当"跨面最大值"恰好等于某一个面自身的长短边时才成立。
    bool coincides = false;
    for (const PlaneEvidence & plane : evidence.planes) {
      if (std::fabs(plane.long_edge_m - max_long) < 1e-9 &&
          std::fabs(plane.short_edge_m - max_short) < 1e-9) {
        coincides = true;
      }
    }
    EXPECT_TRUE(coincides) << "测量尺寸是跨面拼出来的：" << max_long << " x " << max_short;
  }
  EXPECT_FALSE(evidence.dimension_reason.empty());
}

TEST(GeometryEvidence, EmptyInputIsNotOk)
{
  const GeometryEvidence evidence = analyze_geometry_evidence(std::vector<nvwa::facts::Vec3>{});
  EXPECT_EQ(evidence.status, "INSUFFICIENT_DEPTH");
  EXPECT_FALSE(evidence.usable());
  EXPECT_EQ(evidence.face_count, FaceCount::NONE);
}
