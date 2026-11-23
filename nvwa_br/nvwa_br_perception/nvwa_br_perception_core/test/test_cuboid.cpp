// M2：方块棱线 / 立方体重建测试。
//
// 覆盖三条"错了不会崩、只会静默错"的路径：
// 1. 2D 棱线候选：Canny + LSD 提取 ROI 内棱线、筛掉 ROI 外的背景线；
// 2. 3D 棱线恢复：两侧平面交线；单面/无深度/近平行时**显式不可观测**；
// 3. 立方体位姿：顶面平面 + 已知高度反推中心；正方形 90° 对称归一；
//    顶面不可观测时不猜（valid=false）。
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "nvwa_facts/rules.hpp"
#include "nvwa_facts/types.hpp"
#include "nvwa_br_perception_core/cuboid.hpp"
#include "test_support.hpp"

namespace
{
using nvwa::facts::PieceKind;
using nvwa::facts::Vec3;
using nvwa::perception::CuboidOperatorConfig;
using nvwa::perception::DepthSampler;
using nvwa::perception::Edge2D;

cv::Mat white_rect_image(int width, int height, int x0, int y0, int x1, int y1)
{
  cv::Mat img = cv::Mat::zeros(height, width, CV_8UC1);
  cv::rectangle(img, cv::Point(x0, y0), cv::Point(x1, y1), cv::Scalar(255), cv::FILLED);
  return img;
}

DepthSampler vertical_corner_sampler(
  double edge_u, double const_x, double const_y, double z0, double u_scale, double v_scale)
{
  return [=](double u, double v) -> std::optional<Vec3> {
    if (u >= edge_u) {
      // 左半：平面 x = const_x
      return Vec3{const_x, const_y + (u - edge_u) * u_scale, z0 + v * v_scale};
    }
    // 右半：平面 y = const_y
    return Vec3{const_x - (edge_u - u) * u_scale, const_y, z0 + v * v_scale};
  };
}

DepthSampler single_plane_sampler(double const_x)
{
  return [=](double u, double v) -> std::optional<Vec3> {
    return Vec3{const_x, 0.2 + u * 0.001, 0.3 + v * 0.001};
  };
}

class CuboidTest : public ::testing::Test
{
protected:
  CuboidOperatorConfig config_;
};

TEST_F(CuboidTest, ExtractEdgesWithinRoi)
{
  cv::Mat img = white_rect_image(320, 240, 80, 60, 200, 180);
  const std::array<int, 4> roi{{80, 60, 200, 180}};
  const std::vector<Edge2D> edges = nvwa::perception::extract_edges_2d(img, roi, config_);
  EXPECT_GE(edges.size(), 2U);  // 至少两条（上/下或左/右）
  for (const Edge2D & edge : edges) {
    EXPECT_GE(edge.length_px, config_.min_edge_length_px);
    EXPECT_GE(edge.confidence, 0.0);
    EXPECT_LE(edge.confidence, 1.0);
  }
}

TEST_F(CuboidTest, ExtractEdgesRespectsTightRoi)
{
  cv::Mat img = white_rect_image(320, 240, 80, 60, 200, 180);
  // 只完整包含左竖直棱线 (80,60)-(80,180)：其余三条棱线被 ROI 边界截断 -> 被"两端点在
  // ROI 内"的筛选正确丢弃（这是"筛掉背景棱线"的落地，见 extract_edges_2d 注释）。
  const std::array<int, 4> roi{{75, 55, 90, 185}};
  const std::vector<Edge2D> edges = nvwa::perception::extract_edges_2d(img, roi, config_);
  EXPECT_FALSE(edges.empty());
  for (const Edge2D & edge : edges) {
    EXPECT_GE(edge.u0, roi[0] - 6.0);
    EXPECT_LE(edge.u1, roi[2] + 6.0);
    EXPECT_GE(edge.v0, roi[1] - 6.0);
    EXPECT_LE(edge.v1, roi[3] + 6.0);
  }
}

TEST_F(CuboidTest, RecoverVerticalEdgeFromPerpendicularPlanes)
{
  Edge2D edge;
  edge.u0 = 100.0;
  edge.v0 = 50.0;
  edge.u1 = 100.0;
  edge.v1 = 150.0;
  edge.length_px = 100.0;

  const DepthSampler sampler = vertical_corner_sampler(100.0, 0.10, 0.20, 0.30, 0.001, 0.001);
  const auto recovered = nvwa::perception::recover_edge_3d(edge, sampler, config_);
  ASSERT_TRUE(recovered.has_value());
  EXPECT_TRUE(recovered->observable);
  // 交线是竖直线：方向应与 z 轴近平行。
  const Vec3 direction = (recovered->end - recovered->start).normalized();
  EXPECT_NEAR(std::fabs(direction.z), 1.0, 0.05);
  // 端点 x/y 应落在 const_x/const_y 附近。
  EXPECT_NEAR(recovered->start.x, 0.10, 0.01);
  EXPECT_NEAR(recovered->start.y, 0.20, 0.01);
  EXPECT_GT(recovered->length_m, 0.0);
  EXPECT_GT(recovered->confidence, 0.0);
}

TEST_F(CuboidTest, SingleSurfaceEdgeIsNotObservable)
{
  Edge2D edge;
  edge.u0 = 100.0;
  edge.v0 = 50.0;
  edge.u1 = 100.0;
  edge.v1 = 150.0;
  const DepthSampler sampler = single_plane_sampler(0.10);
  const auto recovered = nvwa::perception::recover_edge_3d(edge, sampler, config_);
  EXPECT_FALSE(recovered.has_value());
}

TEST_F(CuboidTest, NoSamplerIsNotObservable)
{
  Edge2D edge;
  edge.u0 = 0.0;
  edge.v0 = 0.0;
  edge.u1 = 10.0;
  edge.v1 = 10.0;
  const auto recovered = nvwa::perception::recover_edge_3d(edge, DepthSampler{}, config_);
  EXPECT_FALSE(recovered.has_value());
}

TEST_F(CuboidTest, FitCuboidFromTopPlane)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const Vec3 top_center{0.5, 0.3, edge};
  // 顶面：z=edge 上的一个 350×350 方形网格（轴对齐）。
  std::vector<Vec3> points;
  for (int i = 0; i <= 12; ++i) {
    for (int j = 0; j <= 12; ++j) {
      points.push_back(Vec3{
        top_center.x - edge / 2.0 + edge * i / 12.0,
        top_center.y - edge / 2.0 + edge * j / 12.0, top_center.z});
    }
  }

  const nvwa::facts::ObservedCuboid cuboid = nvwa::perception::fit_cuboid(
    points, {}, DepthSampler{}, PieceKind::HEAVY_350, config_, 1.0);
  ASSERT_TRUE(cuboid.valid) << cuboid.reason;
  EXPECT_EQ(cuboid.kind, PieceKind::HEAVY_350);
  EXPECT_NEAR(cuboid.pose.position.x, 0.5, 0.01);
  EXPECT_NEAR(cuboid.pose.position.y, 0.3, 0.01);
  // 中心 = 顶面 - 半高。
  EXPECT_NEAR(cuboid.pose.position.z, edge / 2.0, 0.01);
  EXPECT_EQ(cuboid.frame_id, "base_link");
  EXPECT_FALSE(cuboid.visible_faces.empty());
  EXPECT_EQ(cuboid.visible_faces[0], "+Z");
  // 协方差不能全 0（0 = 假装很准）；z 方差应来自顶面残差。
  EXPECT_GT(cuboid.pose_covariance[2], 0.0);
}

TEST_F(CuboidTest, FitCuboidRejectsTooFewTopPoints)
{
  std::vector<Vec3> points;
  for (int i = 0; i < 5; ++i) {
    points.push_back(Vec3{0.5 + i * 0.01, 0.3, 0.35});
  }
  const nvwa::facts::ObservedCuboid cuboid = nvwa::perception::fit_cuboid(
    points, {}, DepthSampler{}, PieceKind::TOP_200, config_, 1.0);
  EXPECT_FALSE(cuboid.valid);
  EXPECT_EQ(cuboid.reason, "TOP_PLANE_UNOBSERVABLE");
}

TEST_F(CuboidTest, FitCuboidNormalizesQuarterTurnYaw)
{
  // 一个 350 正方形，旋转 45° 摆放：最小面积矩形对 45° 有歧义，但 yaw 必须落在
  // (-45°, 45°]。这里用 30° 旋转的方形验证归一后仍在区间内且几何中心不变。
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const Vec3 center{0.5, 0.3, edge / 2.0};
  const double angle = 30.0 * M_PI / 180.0;
  std::vector<Vec3> points;
  const double half = edge / 2.0;
  for (int i = 0; i <= 12; ++i) {
    for (int j = 0; j <= 12; ++j) {
      const double u = -half + edge * i / 12.0;
      const double v = -half + edge * j / 12.0;
      const double x = center.x + u * std::cos(angle) - v * std::sin(angle);
      const double y = center.y + u * std::sin(angle) + v * std::cos(angle);
      points.push_back(Vec3{x, y, edge});
    }
  }
  const nvwa::facts::ObservedCuboid cuboid = nvwa::perception::fit_cuboid(
    points, {}, DepthSampler{}, PieceKind::HEAVY_350, config_, 1.0);
  ASSERT_TRUE(cuboid.valid) << cuboid.reason;
  EXPECT_NEAR(cuboid.pose.position.x, center.x, 0.02);
  EXPECT_NEAR(cuboid.pose.position.y, center.y, 0.02);
  EXPECT_LE(cuboid.pose.yaw, M_PI / 4.0 + 1e-9);
  EXPECT_GT(cuboid.pose.yaw, -M_PI / 4.0 - 1e-9);
}
}  // namespace

// ---------------------------------------------------------------------------
// M9：由可见侧面重建方块（在位塔）
// ---------------------------------------------------------------------------
namespace
{
std::vector<Vec3> side_points(
  const Vec3 & center, double edge, const std::vector<std::pair<double, double>> & normals,
  double z_half = 0.175, int per_side = 20)
{
  std::vector<Vec3> points;
  const double half = edge / 2.0;
  for (const auto & normal : normals) {
    // 面内两个方向：法向绕 Z 转 90° 得切向，再加竖直方向。
    const double tx = -normal.second;
    const double ty = normal.first;
    for (int i = 0; i <= per_side; ++i) {
      for (int j = 0; j <= per_side; ++j) {
        const double u = -half + 2.0 * half * i / per_side;
        const double v = -z_half + 2.0 * z_half * j / per_side;
        points.push_back(Vec3{
          center.x + normal.first * half + tx * u,
          center.y + normal.second * half + ty * u, center.z + v});
      }
    }
  }
  return points;
}
}  // namespace

TEST(CuboidSideFaceTest, TwoPerpendicularFacesRecoverCenter)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const Vec3 truth{1.200, 0.350, 0.175};
  const auto points = side_points(truth, edge, {{1.0, 0.0}, {0.0, 1.0}});
  nvwa::facts::config::CuboidOperatorConfig config;
  const auto cuboid = nvwa::perception::fit_cuboid_from_visible_faces(
    points, PieceKind::HEAVY_350, config, 100.0, "l1_L0", "l1", 0);
  ASSERT_TRUE(cuboid.valid) << cuboid.reason;
  EXPECT_NEAR(cuboid.pose.position.x, truth.x, 0.003);
  EXPECT_NEAR(cuboid.pose.position.y, truth.y, 0.003);
  EXPECT_EQ(cuboid.tower_slot, "l1");
  EXPECT_EQ(cuboid.layer_index, 0);
  // 相邻两面的交线 = 一条竖直棱线，必须落盘。
  ASSERT_FALSE(cuboid.edges_3d.empty());
  EXPECT_EQ(cuboid.edges_3d.front().direction_axis, 2);
  EXPECT_GE(cuboid.edges_3d.front().edge_index, 8);
}

TEST(CuboidSideFaceTest, SingleFaceIsNotEnoughForCenter)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const auto points = side_points(Vec3{1.2, 0.35, 0.175}, edge, {{1.0, 0.0}});
  nvwa::facts::config::CuboidOperatorConfig config;
  const auto cuboid = nvwa::perception::fit_cuboid_from_visible_faces(
    points, PieceKind::HEAVY_350, config, 100.0, "l1_L0", "l1", 0);
  EXPECT_FALSE(cuboid.valid);
  EXPECT_EQ(cuboid.reason, "CENTER_UNOBSERVABLE");
}

TEST(CuboidSideFaceTest, ParallelFacesLeaveOneAxisUnknown)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const auto points =
    side_points(Vec3{1.2, 0.35, 0.175}, edge, {{1.0, 0.0}, {-1.0, 0.0}});
  nvwa::facts::config::CuboidOperatorConfig config;
  const auto cuboid = nvwa::perception::fit_cuboid_from_visible_faces(
    points, PieceKind::HEAVY_350, config, 100.0, "l1_L0", "l1", 0);
  EXPECT_FALSE(cuboid.valid);
  EXPECT_EQ(cuboid.reason, "CENTER_UNOBSERVABLE");
}

TEST(CuboidSideFaceTest, SideObservationReportsZeroTopVisibility)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const auto points = side_points(Vec3{1.2, 0.35, 0.175}, edge, {{1.0, 0.0}, {0.0, -1.0}});
  nvwa::facts::config::CuboidOperatorConfig config;
  const auto cuboid = nvwa::perception::fit_cuboid_from_visible_faces(
    points, PieceKind::HEAVY_350, config, 100.0, "l1_L0", "l1", 0);
  if (cuboid.valid) {
    EXPECT_DOUBLE_EQ(cuboid.top_visible_ratio, 0.0);
  }
  // z 的不确定度来自层切分先验而非测量 -> NaN。
  EXPECT_TRUE(std::isnan(cuboid.pose_covariance[2]));
}

TEST(CuboidSideFaceTest, TooFewPointsIsInsufficient)
{
  nvwa::facts::config::CuboidOperatorConfig config;
  const std::vector<Vec3> points(3, Vec3{1.0, 0.3, 0.2});
  const auto cuboid = nvwa::perception::fit_cuboid_from_visible_faces(
    points, PieceKind::HEAVY_350, config, 100.0, "l1_L0", "l1", 0);
  EXPECT_FALSE(cuboid.valid);
  EXPECT_EQ(cuboid.reason, "INSUFFICIENT_GEOMETRY");
}

TEST(CuboidSideFaceTest, SideFaceYawFollowsRotation)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const double deg = 30.0;
  const double rad = deg * M_PI / 180.0;
  const auto points = side_points(Vec3{1.2, 0.35, 0.175}, edge, {
    {std::cos(rad), std::sin(rad)},
    {-std::sin(rad), std::cos(rad)}});
  nvwa::facts::config::CuboidOperatorConfig config;
  const auto cuboid = nvwa::perception::fit_cuboid_from_visible_faces(
    points, PieceKind::HEAVY_350, config, 100.0, "l1_L0", "l1", 0);
  ASSERT_TRUE(cuboid.valid) << cuboid.reason;
  // 正方形 90° 对称：30° 与 -60° 等价，都归一到 (-45°,45°]。
  const double expected = nvwa::facts::normalize_yaw_quarter_turn(rad);
  EXPECT_NEAR(cuboid.pose.yaw, expected, 0.02);
}

TEST(CuboidSideFaceTest, FourFacesStillGiveCorrectCenter)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const Vec3 truth{0.900, -0.250, 0.175};
  const auto points = side_points(truth, edge, {
    {1.0, 0.0}, {0.0, 1.0}, {-1.0, 0.0}, {0.0, -1.0}});
  nvwa::facts::config::CuboidOperatorConfig config;
  const auto cuboid = nvwa::perception::fit_cuboid_from_visible_faces(
    points, PieceKind::HEAVY_350, config, 100.0, "l1_L0", "l1", 0);
  ASSERT_TRUE(cuboid.valid) << cuboid.reason;
  EXPECT_NEAR(cuboid.pose.position.x, truth.x, 0.003);
  EXPECT_NEAR(cuboid.pose.position.y, truth.y, 0.003);
}

// ---------------------------------------------------------------------------
// 3D -> 2D 投影（T3）：实测 vs 理论 OBB，单面/无效退化
// ---------------------------------------------------------------------------
namespace
{
nvwa::facts::ObservedCuboid projected_test_cuboid()
{
  nvwa::facts::ObservedCuboid cuboid;
  cuboid.valid = true;
  cuboid.pose = nvwa::facts::Pose3(Vec3{0.0, 0.0, 1.0}, 0.0, 0.0, 0.0, "camera");
  cuboid.dimensions = nvwa::facts::Dimensions{0.35, 0.35, 0.35};
  cuboid.visible_faces = {"+Z", "+X"};  // 双面
  nvwa::facts::CuboidEdge3D measured;
  measured.start = Vec3{-0.1, 0.0, 1.0};
  measured.end = Vec3{0.1, 0.0, 1.0};
  measured.observable = true;
  cuboid.edges_3d.push_back(measured);
  return cuboid;
}

nvwa::facts::CameraIntrinsics projected_test_intrinsics()
{
  nvwa::facts::CameraIntrinsics intrinsics;
  intrinsics.fx = 447.0;
  intrinsics.fy = 447.0;
  intrinsics.cx = 424.0;
  intrinsics.cy = 240.0;
  return intrinsics;
}
}  // namespace

TEST(CuboidProjectionTest, ProjectsMeasuredAndInferredEdges)
{
  const nvwa::facts::CameraIntrinsics intrinsics = projected_test_intrinsics();
  const auto projected = nvwa::perception::project_cuboid_edges(projected_test_cuboid(), intrinsics);
  EXPECT_EQ(projected.status, "OK");
  EXPECT_EQ(projected.measured.size(), 1U);
  EXPECT_EQ(projected.inferred.size(), 12U);
  for (const auto & line : projected.measured) {
    EXPECT_TRUE(line.valid);
  }
  for (const auto & line : projected.inferred) {
    EXPECT_TRUE(line.valid);
  }
}

TEST(CuboidProjectionTest, SingleFaceDegradesToSingleFaceOnly)
{
  nvwa::facts::ObservedCuboid cuboid = projected_test_cuboid();
  cuboid.visible_faces = {"+Z"};  // 单面
  const auto projected =
    nvwa::perception::project_cuboid_edges(cuboid, projected_test_intrinsics());
  EXPECT_EQ(projected.status, "SINGLE_FACE_ONLY");
  // 单面可见时位姿不可唯一确定：禁止画 12 条理论 OBB 边（= 伪造八角点）。
  EXPECT_TRUE(projected.inferred.empty());
}

TEST(CuboidProjectionTest, InvalidCuboidIsUnobservable)
{
  nvwa::facts::ObservedCuboid cuboid = projected_test_cuboid();
  cuboid.valid = false;
  const auto projected =
    nvwa::perception::project_cuboid_edges(cuboid, projected_test_intrinsics());
  EXPECT_EQ(projected.status, "UNOBSERVABLE");
  EXPECT_TRUE(projected.measured.empty());
  EXPECT_TRUE(projected.inferred.empty());
}

TEST(CuboidProjectionTest, BehindCameraEdgeIsRejected)
{
  nvwa::facts::ObservedCuboid cuboid = projected_test_cuboid();
  cuboid.pose = nvwa::facts::Pose3(Vec3{0.0, 0.0, -0.5}, 0.0, 0.0, 0.0, "camera");
  const auto projected =
    nvwa::perception::project_cuboid_edges(cuboid, projected_test_intrinsics());
  // 中心在相机后方：理论边投影应全部被拒。
  for (const auto & line : projected.inferred) {
    EXPECT_FALSE(line.valid);
  }
}
