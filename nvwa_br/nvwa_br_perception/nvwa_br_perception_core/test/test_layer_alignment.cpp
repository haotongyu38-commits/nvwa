// M3：层间对齐测试。
//
// 覆盖：
// 1. 完美叠放 -> valid=true，dx/dy/dyaw/tilt≈0，support_overlap≈1；
// 2. 0/5/10/20 mm 横向偏移与 0/1/3/5° 偏转的连续性：偏移超判据 -> CENTER_OFFSET_EXCEEDED；
// 3. 200 塔顶叠 350 中段：不要求边线重合，只按中心偏移/方向/支撑接触判定；
// 4. 上下层任一不可观测 -> UNKNOWN 语义（LOWER/UPPER_UNOBSERVABLE），不猜；
// 5. 支撑重叠不足 / 竖直度超限分别报出。
#include <gtest/gtest.h>

#include <cmath>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/rules.hpp"
#include "nvwa_br_perception_core/layer_alignment.hpp"

#include <array>
#include <string>
#include <utility>
#include <vector>

namespace
{
  using nvwa::facts::Dimensions;
  using nvwa::facts::ObservedCuboid;
  using nvwa::facts::PieceKind;
  using nvwa::facts::Pose3;
  using nvwa::facts::Vec3;
  using nvwa::perception::align_layers;
  using nvwa::perception::support_overlap_ratio;

  ObservedCuboid cuboid(
      const std::string &track, PieceKind kind, double x, double y, double z, double yaw,
      bool valid = true, double tilt_deg = 0.0)
  {
    ObservedCuboid cube;
    cube.track_id = track;
    cube.kind = kind;
    const double edge = kind == PieceKind::TOP_200 ? nvwa::facts::rules::TOP.max_edge_m()
                                                   : nvwa::facts::rules::FOUNDATION.max_edge_m();
    cube.dimensions = Dimensions{edge, edge, edge};
    cube.pose = Pose3{Vec3{x, y, z}, 0.0, 0.0, yaw, "base_link"};
    cube.top_normal = Vec3{0.0, 0.0, 1.0};
    if (tilt_deg > 0.0)
    {
      const double rad = tilt_deg * M_PI / 180.0;
      cube.top_normal = Vec3{std::sin(rad), 0.0, std::cos(rad)}.normalized();
    }
    cube.valid = valid;
    cube.confidence = 0.9;
    return cube;
  }

  class LayerAlignmentTest : public ::testing::Test
  {
  protected:
    nvwa::facts::config::LayerAlignmentConfig config_;
  };

  TEST_F(LayerAlignmentTest, PerfectStackIsAligned)
  {
    const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
    const ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
    const ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, 0.0);
    const auto result = align_layers(lower, upper, config_, "l1_public_1");
    EXPECT_TRUE(result.valid) << result.reason;
    EXPECT_NEAR(result.dx_m, 0.0, 1e-6);
    EXPECT_NEAR(result.dy_m, 0.0, 1e-6);
    EXPECT_NEAR(result.delta_yaw_rad, 0.0, 1e-6);
    EXPECT_NEAR(result.tilt_deg, 0.0, 1e-6);
    EXPECT_NEAR(result.support_overlap_ratio, 1.0, 0.02);
    EXPECT_EQ(result.tower_slot, "l1_public_1");
  }

  TEST_F(LayerAlignmentTest, CenterOffsetThresholds)
  {
    const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
    const ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);

    for (const double dx : {0.005, 0.010, 0.020})
    {
      const ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0 + dx, 0.3, edge * 1.5, 0.0);
      const auto result = align_layers(lower, upper, config_);
      EXPECT_NEAR(result.dx_m, dx, 1e-6);
      if (dx <= config_.center_tolerance_m + 1e-9)
      {
        EXPECT_TRUE(result.valid) << "dx=" << dx;
      }
      else
      {
        EXPECT_FALSE(result.valid);
        EXPECT_EQ(result.reason, "CENTER_OFFSET_EXCEEDED") << "dx=" << dx;
      }
    }
  }

  TEST_F(LayerAlignmentTest, YawThresholdAndQuarterTurnSymmetry)
  {
    const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
    const ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);

    for (const double dyaw_deg : {1.0, 3.0, 5.0})
    {
      const double dyaw = dyaw_deg * M_PI / 180.0;
      const ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, dyaw);
      const auto result = align_layers(lower, upper, config_);
      EXPECT_NEAR(result.delta_yaw_rad, dyaw, 1e-6);
      if (dyaw_deg <= config_.max_delta_yaw_deg + 1e-9)
      {
        EXPECT_TRUE(result.valid) << "dyaw=" << dyaw_deg;
      }
      else
      {
        EXPECT_FALSE(result.valid);
        EXPECT_EQ(result.reason, "YAW_EXCEEDED") << "dyaw=" << dyaw_deg;
      }
    }

    // 90° 旋转：正方形等价，归一后 delta_yaw≈0 -> valid。
    const ObservedCuboid upper90 =
        cuboid("upper90", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, M_PI / 2.0);
    const auto result90 = align_layers(lower, upper90, config_);
    EXPECT_NEAR(result90.delta_yaw_rad, 0.0, 1e-6);
    EXPECT_TRUE(result90.valid);
  }

  TEST_F(LayerAlignmentTest, Top200OnMiddle350)
  {
    const double mid_edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
    const double top_edge = nvwa::facts::rules::TOP.max_edge_m();
    const ObservedCuboid lower = cuboid("mid", PieceKind::HEAVY_350, 1.0, 0.3, mid_edge / 2.0, 0.0);
    const ObservedCuboid upper =
        cuboid("top", PieceKind::TOP_200, 1.0, 0.3, mid_edge + top_edge / 2.0, 0.0);
    const auto result = align_layers(lower, upper, config_);
    EXPECT_TRUE(result.valid) << result.reason;
    // 中心对齐、方向一致，200 的底面完全落在 350 顶面内 -> 支撑重叠 = 1.0。
    // 这正是清单强调的：200/350 不要求边线重合，按中心偏移/方向/支撑接触判定。
    EXPECT_NEAR(result.support_overlap_ratio, 1.0, 0.01);
  }

  TEST_F(LayerAlignmentTest, LowerUnobservableIsUnknown)
  {
    const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
    const ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0, false);
    const ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, 0.0);
    const auto result = align_layers(lower, upper, config_);
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.reason, "LOWER_UNOBSERVABLE");
  }

  TEST_F(LayerAlignmentTest, UpperUnobservableIsUnknown)
  {
    const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
    const ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
    const ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, 0.0, false);
    const auto result = align_layers(lower, upper, config_);
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.reason, "UPPER_UNOBSERVABLE");
  }

  TEST_F(LayerAlignmentTest, TiltExceededIsReported)
  {
    const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
    const ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
    const ObservedCuboid upper =
        cuboid("upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, 0.0, true, /*tilt=*/5.0);
    const auto result = align_layers(lower, upper, config_);
    EXPECT_FALSE(result.valid);
    EXPECT_EQ(result.reason, "TILT_EXCEEDED");
    EXPECT_NEAR(result.tilt_deg, 5.0, 1e-6);
  }
} // namespace

// ---------------------------------------------------------------------------
// M9 验收：对应棱线的逐边误差、配对关联、三值判定
// ---------------------------------------------------------------------------
namespace
{
  void add_vertical_edges(
      ObservedCuboid &cube, double yaw, double confidence = 0.9, double noise = 0.0)
  {
    const double half = cube.dimensions.length / 2.0;
    const double hz = cube.dimensions.height / 2.0;
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    // 竖直棱 8..11 的 (x', y') 符号，与 cuboid.hpp 的编号表一致。
    const std::array<std::pair<int, int>, 4> signs{{{8, 0}, {9, 1}, {10, 2}, {11, 3}}};
    const std::array<std::array<double, 2>, 4> offsets{{{{half, half}}, {{half, -half}}, {{-half, -half}}, {{-half, half}}}};
    cube.edges_3d.clear();
    for (std::size_t index = 0; index < offsets.size(); ++index)
    {
      const double lx = offsets[index][0] + noise;
      const double ly = offsets[index][1];
      nvwa::facts::CuboidEdge3D edge;
      edge.start = Vec3{
          cube.pose.position.x + c * lx - s * ly,
          cube.pose.position.y + s * lx + c * ly, cube.pose.position.z - hz};
      edge.end = Vec3{
          cube.pose.position.x + c * lx - s * ly,
          cube.pose.position.y + s * lx + c * ly, cube.pose.position.z + hz};
      edge.length_m = cube.dimensions.height;
      edge.observable = true;
      edge.confidence = confidence;
      edge.edge_index = signs[index].first;
      edge.cuboid_id = cube.track_id;
      edge.direction_axis = 2;
      cube.edges_3d.push_back(edge);
    }
    cube.visible_edge_count = 4;
  }
} // namespace

TEST_F(LayerAlignmentTest, MatchesCorrespondingVerticalEdges)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.008, 0.294, edge * 1.5, 0.0);
  add_vertical_edges(lower, 0.0);
  add_vertical_edges(upper, 0.0);

  const auto pairs = nvwa::perception::match_edges(lower, upper);
  ASSERT_EQ(pairs.size(), 4U);
  for (const auto &pair : pairs)
  {
    EXPECT_TRUE(pair.observable);
    EXPECT_EQ(pair.direction_axis, 2);
    EXPECT_NEAR(pair.distance_m, std::hypot(0.008, 0.006), 1e-4);
    EXPECT_NEAR(pair.angle_deg, 0.0, 1e-4);
    // 带符号偏移：上层在 +X/+Y 方向各偏了 8/6 mm，转回下层系后同号。
    EXPECT_NEAR(pair.offset_x_m, 0.008, 1e-4);
    EXPECT_NEAR(pair.offset_y_m, -0.006, 1e-4);
  }
}

TEST_F(LayerAlignmentTest, EdgeErrorGrowsWithOffset)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  add_vertical_edges(lower, 0.0);

  for (const double offset : {0.005, 0.010, 0.020})
  {
    ObservedCuboid upper = cuboid(
        "upper", PieceKind::HEAVY_350, 1.0 + offset, 0.3, edge * 1.5, 0.0);
    add_vertical_edges(upper, 0.0);
    const auto pairs = nvwa::perception::match_edges(lower, upper);
    ASSERT_EQ(pairs.size(), 4U) << offset;
    for (const auto &pair : pairs)
    {
      EXPECT_NEAR(pair.distance_m, offset, 1e-4) << offset;
    }
  }
}

TEST_F(LayerAlignmentTest, EdgeAngleErrorGrowsWithYaw)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  add_vertical_edges(lower, 0.0);

  for (const double deg : {1.0, 3.0, 5.0})
  {
    const double rad = deg * M_PI / 180.0;
    // 竖直棱线与 yaw 无关（绕自身轴转不改变它的方向），所以夹角误差应≈0；
    // 这里检验的是**判据方向正确**：竖直棱不能被误报成"有夹角"。
    ObservedCuboid upper = cuboid(
        "upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, rad);
    add_vertical_edges(upper, rad);
    const auto pairs = nvwa::perception::match_edges(lower, upper);
    ASSERT_EQ(pairs.size(), 4U) << deg;
    for (const auto &pair : pairs)
    {
      EXPECT_NEAR(pair.angle_deg, 0.0, 1e-3) << deg;
    }
  }
}

TEST_F(LayerAlignmentTest, HorizontalEdgeAngleReflectsYaw)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, 0.0);

  const auto add_top_edges = [&](ObservedCuboid &cube, double yaw)
  {
    const double half = cube.dimensions.length / 2.0;
    const double top_z = cube.pose.position.z + cube.dimensions.height / 2.0;
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const auto push = [&](double x0, double y0, double x1, double y1, int index)
    {
      nvwa::facts::CuboidEdge3D edge3d;
      edge3d.start = Vec3{
          cube.pose.position.x + c * x0 - s * y0, cube.pose.position.y + s * x0 + c * y0, top_z};
      edge3d.end = Vec3{
          cube.pose.position.x + c * x1 - s * y1, cube.pose.position.y + s * x1 + c * y1, top_z};
      edge3d.length_m = (edge3d.end - edge3d.start).norm();
      edge3d.observable = true;
      edge3d.confidence = 0.9;
      edge3d.edge_index = index;
      edge3d.direction_axis = (index == 0 || index == 2) ? 0 : 1;
      cube.edges_3d.push_back(edge3d);
    };
    push(-half, half, half, half, 0); // 平行 X
    push(-half, -half, half, -half, 2);
    push(half, -half, half, half, 1); // 平行 Y
    push(-half, -half, -half, half, 3);
  };
  add_top_edges(lower, 0.0);
  add_top_edges(upper, 5.0 * M_PI / 180.0);

  const auto pairs = nvwa::perception::match_edges(lower, upper);
  ASSERT_EQ(pairs.size(), 4U);
  for (const auto &pair : pairs)
  {
    EXPECT_NEAR(pair.angle_deg, 5.0, 1e-2);
  }
}

TEST_F(LayerAlignmentTest, UnmatchedEdgesAreNotPenalized)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, 0.0);
  add_vertical_edges(lower, 0.0);
  add_vertical_edges(upper, 0.0);
  // 上层只留下第 8 条棱线，其余被遮挡。
  upper.edges_3d.resize(1);

  const auto pairs = nvwa::perception::match_edges(lower, upper);
  EXPECT_EQ(pairs.size(), 1U);
  EXPECT_EQ(pairs[0].lower_edge_index, 8);
}

TEST_F(LayerAlignmentTest, InsufficientEdgesLeavesEdgeFlagFalse)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, 0.0);
  add_vertical_edges(lower, 0.0);
  add_vertical_edges(upper, 0.0);
  upper.edges_3d.resize(1);

  const auto result = align_layers(lower, upper, config_);
  EXPECT_TRUE(result.valid) << result.reason;
  EXPECT_FALSE(result.edge_alignment_valid);
  EXPECT_EQ(result.edge_match_count, 1);
}

TEST_F(LayerAlignmentTest, AlignedEdgesGiveZeroCorrection)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, 0.0);
  add_vertical_edges(lower, 0.0);
  add_vertical_edges(upper, 0.0);

  const auto result = align_layers(lower, upper, config_);
  EXPECT_TRUE(result.valid) << result.reason;
  EXPECT_TRUE(result.edge_alignment_valid);
  EXPECT_EQ(result.edge_match_count, 4);
  EXPECT_NEAR(result.correction_x_m, 0.0, 1e-4);
  EXPECT_NEAR(result.correction_y_m, 0.0, 1e-4);
  EXPECT_LT(result.edge_max_error_m, 1e-4);
}

TEST_F(LayerAlignmentTest, CorrectionPointsTowardsOffset)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.020, 0.290, edge * 1.5, 0.0);
  add_vertical_edges(lower, 0.0);
  add_vertical_edges(upper, 0.0);

  const auto result = align_layers(lower, upper, config_);
  EXPECT_NEAR(result.correction_x_m, 0.020, 1e-4);
  EXPECT_NEAR(result.correction_y_m, -0.010, 1e-4);
}

TEST_F(LayerAlignmentTest, RejectsFrameMismatch)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, 0.0);
  upper.frame_id = "map";
  const auto result = align_layers(lower, upper, config_);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "FRAME_MISMATCH");
}

TEST_F(LayerAlignmentTest, RejectsStampMismatch)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0, 0.3, edge * 1.5, 0.0);
  lower.stamp_s = 100.0;
  upper.stamp_s = 100.2; // 200 ms 差 >> max_pair_stamp_delta_s
  const auto result = align_layers(lower, upper, config_);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "STAMP_MISMATCH");
}

TEST_F(LayerAlignmentTest, HighUncertaintyYieldsUnknown)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.004, 0.3, edge * 1.5, 0.0);
  // 单方向 8 mm / 5 mm 的 1σ（槽位语义是方差）：合成 9.4 mm > 5 mm 门限。
  // 点估计 4 mm 看起来"合格"，但真实值可能在 20 mm 外 —— 不能因此宣布合格。
  lower.pose_covariance[0] = 0.008 * 0.008;
  lower.pose_covariance[1] = 0.005 * 0.005;
  upper.pose_covariance[0] = 0.0;
  upper.pose_covariance[1] = 0.0;
  const auto result = align_layers(lower, upper, config_);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "CENTER_UNCERTAIN");
  EXPECT_GT(result.center_uncertainty_m, config_.pair_center_uncertainty_max_m);
}

TEST_F(LayerAlignmentTest, HighUncertaintyStillRejectsClearOffset)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.050, 0.3, edge * 1.5, 0.0);
  lower.pose_covariance[0] = 0.006 * 0.006;
  lower.pose_covariance[1] = 0.0;
  upper.pose_covariance[0] = 0.0;
  upper.pose_covariance[1] = 0.0;
  const auto result = align_layers(lower, upper, config_);
  EXPECT_FALSE(result.valid);
  EXPECT_EQ(result.reason, "CENTER_OFFSET_EXCEEDED");
}

TEST_F(LayerAlignmentTest, PairingNeverCrossesTowers)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  std::vector<ObservedCuboid> cuboids;
  // A 塔底层在 (1.0, 0.3)，B 塔底层在 (1.0+0.40, 0.3)：中心相距 400 mm。
  ObservedCuboid a0 = cuboid("a0", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  a0.tower_slot = "l1_public_1";
  a0.layer_index = 0;
  ObservedCuboid b0 = cuboid("b0", PieceKind::HEAVY_350, 1.4, 0.3, edge / 2.0, 0.0);
  b0.tower_slot = "l1_public_2";
  b0.layer_index = 0;
  // A 塔顶层恰好在 B 塔底层的"正上方"高度：几何上像一个叠放关系。
  ObservedCuboid b1 = cuboid("b1", PieceKind::HEAVY_350, 1.4, 0.3, edge * 1.5, 0.0);
  b1.tower_slot = "l1_public_2";
  b1.layer_index = 1;
  cuboids = {a0, b0, b1};

  const auto pairs = nvwa::perception::pair_layers(cuboids, config_);
  ASSERT_EQ(pairs.size(), 1U);
  EXPECT_EQ(cuboids[pairs[0].lower_index].track_id, "b0");
  EXPECT_EQ(cuboids[pairs[0].upper_index].track_id, "b1");
  EXPECT_EQ(pairs[0].tower_slot, "l1_public_2");
}

TEST_F(LayerAlignmentTest, PairingRequiresAdjacentLayers)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid l0 = cuboid("l0", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  l0.tower_slot = "s";
  l0.layer_index = 0;
  ObservedCuboid l2 = cuboid("l2", PieceKind::TOP_200, 1.0, 0.3, edge + 0.10, 0.0);
  l2.tower_slot = "s";
  l2.layer_index = 2;
  const std::vector<ObservedCuboid> cuboids{l0, l2};

  EXPECT_TRUE(nvwa::perception::pair_layers(cuboids, config_).empty());
}

TEST_F(LayerAlignmentTest, PairingRequiresSameColumn)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  ObservedCuboid lower = cuboid("lower", PieceKind::HEAVY_350, 1.0, 0.3, edge / 2.0, 0.0);
  ObservedCuboid upper = cuboid("upper", PieceKind::HEAVY_350, 1.0 + 0.60, 0.3, edge * 1.5, 0.0);
  lower.tower_slot = "s";
  upper.tower_slot = "s";
  lower.layer_index = 0;
  upper.layer_index = 1;
  const std::vector<ObservedCuboid> cuboids{lower, upper};
  EXPECT_TRUE(nvwa::perception::pair_layers(cuboids, config_).empty());
}

// ---------------------------------------------------------------------------
// S0：整塔层间对齐聚合
// ---------------------------------------------------------------------------
namespace
{
  nvwa::facts::LayerPairAlignment good_pair(int lower, bool edges = true)
  {
    const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
    ObservedCuboid a = cuboid("L" + std::to_string(lower), PieceKind::HEAVY_350,
                              1.0, 0.3, edge / 2.0, 0.0);
    ObservedCuboid b = cuboid("L" + std::to_string(lower + 1), PieceKind::HEAVY_350,
                              1.0, 0.3, edge * 1.5, 0.0);
    if (edges)
    {
      add_vertical_edges(a, 0.0);
      add_vertical_edges(b, 0.0);
    }
    nvwa::facts::config::LayerAlignmentConfig config;
    nvwa::facts::LayerPairAlignment pair;
    pair.lower_layer = lower;
    pair.upper_layer = lower + 1;
    pair.observable = true;
    pair.alignment = align_layers(a, b, config);
    return pair;
  }
} // namespace

TEST(TowerAggregation, AllPairsVerifiedIsVerified)
{
  std::vector<nvwa::facts::LayerPairAlignment> pairs{good_pair(0), good_pair(1)};
  const auto snapshot = nvwa::perception::aggregate_tower_alignment(pairs, 2, true, "l1");
  EXPECT_TRUE(snapshot.verified) << snapshot.reason;
  EXPECT_TRUE(snapshot.complete);
  EXPECT_EQ(snapshot.verified_pairs, 2);
  EXPECT_EQ(snapshot.required_pairs, 2);
  EXPECT_EQ(snapshot.tower_slot, "l1");
}

TEST(TowerAggregation, OneFailedPairFailsWholeTower)
{
  auto first = good_pair(0);
  auto second = good_pair(1);
  // 人为把第二对判成不合格（模拟上层偏 20 mm）。
  second.alignment.valid = false;
  second.alignment.reason = "CENTER_OFFSET_EXCEEDED";
  const auto snapshot = nvwa::perception::aggregate_tower_alignment(
      {first, second}, 2, true, "l1");
  EXPECT_FALSE(snapshot.verified);
  EXPECT_EQ(snapshot.reason, "CENTER_OFFSET_EXCEEDED");
  EXPECT_EQ(snapshot.verified_pairs, 1);
}

TEST(TowerAggregation, MissingPairIsNotVerified)
{
  const auto snapshot = nvwa::perception::aggregate_tower_alignment({}, 2, true, "l1");
  EXPECT_FALSE(snapshot.verified);
  EXPECT_EQ(snapshot.reason, "LAYER_PAIR_MISSING");
  EXPECT_EQ(snapshot.observed_pairs, 0);
}

TEST(TowerAggregation, UnobservablePairIsDistinctFromFailure)
{
  nvwa::facts::LayerPairAlignment missing;
  missing.lower_layer = 1;
  missing.upper_layer = 2;
  missing.observable = false;
  missing.alignment.reason = "UPPER_UNOBSERVABLE";
  const auto snapshot = nvwa::perception::aggregate_tower_alignment(
      {good_pair(0), missing}, 2, true, "l1");
  EXPECT_FALSE(snapshot.verified);
  EXPECT_EQ(snapshot.reason, "LAYER_PAIR_UNOBSERVABLE");
}

TEST(TowerAggregation, CenterOnlyWithoutEdgesIsNotVerified)
{
  auto pair = good_pair(0, /*edges=*/false);
  ASSERT_TRUE(pair.alignment.valid);
  ASSERT_FALSE(pair.alignment.edge_alignment_valid);
  const auto strict = nvwa::perception::aggregate_tower_alignment({pair}, 1, true, "l1");
  EXPECT_FALSE(strict.verified);
  EXPECT_EQ(strict.reason, "EDGE_EVIDENCE_MISSING");
  // 显式声明"不要求棱线证据"时才允许通过 —— 这是配置上的自觉选择，不是默认。
  const auto relaxed = nvwa::perception::aggregate_tower_alignment({pair}, 1, false, "l1");
  EXPECT_TRUE(relaxed.verified) << relaxed.reason;
}

TEST(TowerAggregation, SingleLayerNeedsNoPair)
{
  const auto snapshot = nvwa::perception::aggregate_tower_alignment({}, 0, true, "l1");
  EXPECT_TRUE(snapshot.verified);
  EXPECT_TRUE(snapshot.reason.empty());
  EXPECT_EQ(snapshot.required_pairs, 0);
}

TEST(TowerAggregation, RequiredPairCountFromLayers)
{
  EXPECT_EQ(nvwa::perception::required_pair_count(0), 0);
  EXPECT_EQ(nvwa::perception::required_pair_count(1), 0);
  EXPECT_EQ(nvwa::perception::required_pair_count(2), 1);
  EXPECT_EQ(nvwa::perception::required_pair_count(3), 2);
  EXPECT_EQ(nvwa::perception::required_pair_count(4), 2);
}

TEST(TowerAggregation, AggregationIsOrderIndependent)
{
  auto first = good_pair(0);
  auto second = good_pair(1);
  second.alignment.valid = false;
  second.alignment.reason = "YAW_EXCEEDED";
  const auto forward = nvwa::perception::aggregate_tower_alignment(
      {first, second}, 2, true, "l1");
  const auto reverse = nvwa::perception::aggregate_tower_alignment(
      {second, first}, 2, true, "l1");
  EXPECT_EQ(forward.verified, reverse.verified);
  EXPECT_EQ(forward.reason, reverse.reason);
  ASSERT_EQ(forward.pairs.size(), 2U);
  EXPECT_LT(forward.pairs[0].lower_layer, forward.pairs[1].lower_layer);
}
