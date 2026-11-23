// 算子测试：用**规则尺寸**的合成点云验证六个算子的判据。
//
// 测试数据的构造原则：
// 1. 尺寸一律从 rules.hpp 取（350 / 200 / Ø180 / Ø200），不在测试里重写常数 ——
//    否则测试和实现会各写一份"真理"，一起错。
// 2. 每个用例都同时断言**正面结论**与**弃权行为**：UNKNOWN 必须能被正确产出，
//    否则"看不见却硬给结论"这种事故无法被发现。
// 3. 关键几何关系（翻转轴、层心距）用独立复算验证，不依赖被测代码自己的中间量。
#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "nvwa_facts/geometry.hpp"
#include "nvwa_facts/rules.hpp"
#include "nvwa_br_perception_core/operators.hpp"
#include "test_support.hpp"

namespace
{
using nvwa::facts::TeamColor;
using nvwa::facts::TowerState;
using nvwa::facts::TruthValue;
using nvwa::facts::UpFace;
using nvwa::facts::Vec3;
using nvwa::perception::BallOperator;
using nvwa::perception::BoxOperator;
using nvwa::perception::HoleOperator;
using nvwa::perception::OperatorResult;
using nvwa::perception::SlotOperator;
using nvwa::perception::LogoOperator;
using nvwa::perception::TopFaceOperator;

nvwa::facts::color::ChromaticityColorModel make_color_model(
  const nvwa::facts::config::VisionConfig & config)
{
  nvwa::facts::color::ColorModelOptions options;
  options.pure_dominance = config.cameras.face.pure_dominance;
  options.mixed_low = config.cameras.face.mixed_low;
  options.mixed_high = config.cameras.face.mixed_high;
  options.min_coverage = config.cameras.face.min_coverage;
  return nvwa::facts::color::ChromaticityColorModel(options);
}

class OperatorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    config_ = nvwa::perception::test_support::make_config();
    color_ = make_color_model(config_);
  }

  nvwa::facts::config::VisionConfig config_;
  nvwa::facts::color::ChromaticityColorModel color_;
};

// ---------------------------------------------------------------------------
// O_box
// ---------------------------------------------------------------------------
TEST_F(OperatorTest, BoxSingleOnGround)
{
  BoxOperator op(config_.operators.box);
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const std::vector<Vec3> points =
    nvwa::perception::test_support::cube_points(Vec3{0.9, 0.0, edge / 2.0}, edge);
  const OperatorResult result =
    op.fit(points, 35.0, 4200, TeamColor::RED);

  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();
  ASSERT_TRUE(result.payload.center.has_value());
  EXPECT_NEAR(result.payload.center->x, 0.9, 0.02);
  EXPECT_NEAR(result.payload.center->z, edge / 2.0, 0.02);
  ASSERT_TRUE(result.payload.edge_m.has_value());
  const auto & edges = *result.payload.edge_m;
  EXPECT_NEAR(std::max(edges[0], edges[1]), edge, 0.01);
  // 单放一件不应被判成"下面压着东西"（这是最容易写错的一条：用接缝带判据会恒为 1）。
  EXPECT_EQ(result.payload.stack_index, 0);
  // 4 重对称归一：结果必须落在 (-45°, 45°]。
  ASSERT_TRUE(result.payload.yaw_normalized_rad.has_value());
  const double quarter = M_PI / 4.0;
  EXPECT_LE(std::fabs(*result.payload.yaw_normalized_rad), quarter + 1e-9);
}

TEST_F(OperatorTest, BoxStackedReportsStackIndex)
{
  BoxOperator op(config_.operators.box);
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  std::vector<Vec3> points =
    nvwa::perception::test_support::cube_points(Vec3{0.9, 0.0, edge / 2.0}, edge);
  const std::vector<Vec3> upper =
    nvwa::perception::test_support::cube_points(Vec3{0.9, 0.0, edge * 1.5}, edge);
  points.insert(points.end(), upper.begin(), upper.end());

  const OperatorResult result = op.fit(points, 35.0, 4200);
  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();
  EXPECT_EQ(result.payload.stack_index, 1);
  ASSERT_TRUE(result.payload.top_center.has_value());
  EXPECT_NEAR(result.payload.top_center->z, edge * 2.0, 0.02);
}

TEST_F(OperatorTest, BoxViewAngleMissingIsUnknown)
{
  BoxOperator op(config_.operators.box);
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const OperatorResult result = op.fit(
    nvwa::perception::test_support::cube_points(Vec3{0.9, 0.0, 0.175}, edge), std::nullopt, 4200);
  EXPECT_EQ(result.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "VIEW_UNSATISFIED");
}

TEST_F(OperatorTest, BoxTooFewPixelsIsUnknown)
{
  BoxOperator op(config_.operators.box);
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const OperatorResult result = op.fit(
    nvwa::perception::test_support::cube_points(Vec3{0.9, 0.0, 0.175}, edge), 35.0, 100);
  EXPECT_EQ(result.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "VIEW_UNSATISFIED");
}

TEST_F(OperatorTest, BoxWrongSizeIsFalseNotUnknown)
{
  BoxOperator op(config_.operators.box);
  const OperatorResult result = op.fit(
    nvwa::perception::test_support::cube_points(Vec3{0.9, 0.0, 0.1}, 0.20), 35.0, 4200);
  EXPECT_EQ(result.truth, TruthValue::FALSE);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "DIMENSION_OR_PLANE_OUT_OF_TOLERANCE");
}

// ---------------------------------------------------------------------------
// O_top
// ---------------------------------------------------------------------------
TEST_F(OperatorTest, TopMixedFaceUpNeedsFlipAndAxisVerifies)
{
  const TopFaceOperator op(config_.operators.top, color_);
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  const Vec3 center{0.9, 0.3, edge / 2.0};
  const std::vector<Vec3> points =
    nvwa::perception::test_support::cube_visible_surfaces(center, edge, {"+Z", "+X", "+Y"});

  const OperatorResult result = op.analyze(
    points, 30.0, nvwa::perception::test_support::face_probe(), TeamColor::RED);
  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();
  ASSERT_TRUE(result.payload.up_face.has_value());
  EXPECT_EQ(*result.payload.up_face, UpFace::MIXED);

  ASSERT_TRUE(result.payload.flip.has_value());
  const nvwa::facts::FlipPlan & flip = *result.payload.flip;
  EXPECT_TRUE(flip.needed);
  EXPECT_EQ(flip.target_color, TeamColor::RED);
  // 三值语义：朝上 MIXED 必须翻，且有有效翻转方案、朝向可观测。
  EXPECT_TRUE(flip.flip_required);
  EXPECT_TRUE(flip.flip_plan_valid);
  EXPECT_TRUE(flip.orientation_observable);
  const Vec3 rotated = nvwa::facts::geometry::rotate_about_axis(
    flip.source_face_normal, flip.axis, flip.angle_deg);
  EXPECT_LT(rotated.angle_to_deg(nvwa::facts::Z_AXIS),
            config_.operators.top.flip_tolerance_deg);
  // 轴必须是水平的（绕水平轴翻转）。
  EXPECT_NEAR(flip.axis.z, 0.0, 1e-6);
}

TEST_F(OperatorTest, TopPureFaceUpNeedsNoFlip)
{
  const TopFaceOperator op(config_.operators.top, color_);
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  const Vec3 center{0.9, 0.3, edge / 2.0};
  const std::vector<Vec3> points =
    nvwa::perception::test_support::cube_visible_surfaces(center, edge, {"+Z", "+X", "+Y"});

  const OperatorResult result = op.analyze(
    points, 30.0, nvwa::perception::test_support::face_probe(false), TeamColor::RED);
  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();
  ASSERT_TRUE(result.payload.up_face.has_value());
  EXPECT_EQ(*result.payload.up_face, UpFace::PURE_RED);
  EXPECT_TRUE(nvwa::facts::usable_for_scoring(*result.payload.up_face));
  ASSERT_TRUE(result.payload.flip.has_value());
  EXPECT_FALSE(result.payload.flip->needed);
  // 三值语义：纯色朝上无需翻；但"不翻"也是有效结论（plan_valid=true），朝向可观测。
  EXPECT_FALSE(result.payload.flip->flip_required);
  EXPECT_TRUE(result.payload.flip->flip_plan_valid);
  EXPECT_TRUE(result.payload.flip->orientation_observable);
}

TEST_F(OperatorTest, TopMixedUpWithoutPureSideHasNoValidPlan)
{
  const TopFaceOperator op(config_.operators.top, color_);
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  const Vec3 center{0.9, 0.3, edge / 2.0};
  // 只有朝上的面 + 一个竖直的混色侧面（+Y 是混色）：看不到纯色面，判不出翻哪侧。
  const std::vector<Vec3> points =
    nvwa::perception::test_support::cube_visible_surfaces(center, edge, {"+Z", "+Y"});

  const OperatorResult result = op.analyze(
    points, 30.0, nvwa::perception::test_support::face_probe(), TeamColor::RED);
  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();
  ASSERT_TRUE(result.payload.up_face.has_value());
  EXPECT_EQ(*result.payload.up_face, UpFace::MIXED);

  ASSERT_TRUE(result.payload.flip.has_value());
  const nvwa::facts::FlipPlan & flip = *result.payload.flip;
  EXPECT_TRUE(flip.flip_required);    // 必须翻
  EXPECT_FALSE(flip.flip_plan_valid); // 但没有有效翻转方案
  EXPECT_FALSE(flip.orientation_observable);
  EXPECT_FALSE(flip.needed);          // 兼容字段：不可执行翻转
}

TEST_F(OperatorTest, TopNoColorSourceIsUnknown)
{  const TopFaceOperator op(config_.operators.top, color_);
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  const Vec3 center{0.9, 0.3, edge / 2.0};
  const OperatorResult result = op.analyze(
    nvwa::perception::test_support::cube_points(center, edge), 30.0, nvwa::perception::ColorProbe{},
    std::nullopt);
  EXPECT_EQ(result.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "NO_COLOR_SOURCE");
}

TEST_F(OperatorTest, TopTooVerticalViewIsUnknown)
{
  const TopFaceOperator op(config_.operators.top, color_);
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  const Vec3 center{0.9, 0.3, edge / 2.0};
  const OperatorResult result = op.analyze(
    nvwa::perception::test_support::cube_points(center, edge), 5.0,
    nvwa::perception::test_support::face_probe(), std::nullopt);
  EXPECT_EQ(result.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "VIEW_UNSATISFIED");
}

TEST(MixedFaceSemantics, CannotScore)
{
  EXPECT_FALSE(nvwa::facts::usable_for_scoring(UpFace::MIXED));
  EXPECT_EQ(nvwa::facts::up_face_color(UpFace::MIXED), TeamColor::UNKNOWN);
  EXPECT_TRUE(nvwa::facts::usable_for_scoring(UpFace::PURE_RED));
  EXPECT_EQ(nvwa::facts::up_face_color(UpFace::PURE_BLUE), TeamColor::BLUE);
}

// ---------------------------------------------------------------------------
// O_slot
// ---------------------------------------------------------------------------
class SlotOperatorTest : public OperatorTest
{
protected:
  void SetUp() override
  {
    OperatorTest::SetUp();
    base_z_ = nvwa::facts::rules::FIELD.l1_build_floor_z_m();
  }

  std::vector<Vec3> tower(int layers, const std::vector<double> & x_offsets = {}) const
  {
    return nvwa::perception::test_support::stacked_tower_points(
      1.2, 0.3, base_z_, layers, x_offsets);
  }

  double base_z_ = 0.0;
};

TEST_F(SlotOperatorTest, EmptySlotWhenNoPoints)
{
  const SlotOperator op(config_.operators.slot);
  const OperatorResult result = op.inspect_cloud({}, base_z_, 30.0);
  EXPECT_EQ(result.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "INSUFFICIENT_POINTS");
}

TEST_F(SlotOperatorTest, OneTwoThreeLayers)
{
  const SlotOperator op(config_.operators.slot);
  struct Case {
    int layers;
    TowerState state;
    double height;
  };
  const std::vector<Case> cases{
    {1, TowerState::FOUNDATION_PLACED, 0.350},
    {2, TowerState::STACK_READY, 0.700},
    {3, TowerState::COMPLETE, 0.900}};
  for (const Case & item : cases) {
    const OperatorResult result =
      op.inspect_cloud(tower(item.layers), base_z_, 30.0, UpFace::PURE_RED);
    ASSERT_EQ(result.truth, TruthValue::TRUE) << "layers=" << item.layers << " "
                                              << result.to_json();
    ASSERT_TRUE(result.payload.state.has_value());
    EXPECT_EQ(*result.payload.state, item.state);
    ASSERT_TRUE(result.payload.height_m.has_value());
    EXPECT_NEAR(*result.payload.height_m, item.height, 0.02);
  }
}

TEST_F(SlotOperatorTest, CompleteTowerReportsRealHeight)
{
  const SlotOperator op(config_.operators.slot);
  const OperatorResult result = op.inspect_cloud(tower(3), base_z_, 30.0, UpFace::PURE_RED);
  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();
  EXPECT_NEAR(*result.payload.height_m, 0.900, 0.02);
  EXPECT_NEAR(*result.payload.top_edge_m, nvwa::facts::rules::TOP.max_edge_m(), 0.03);
  EXPECT_TRUE(result.payload.verticality_valid);
  EXPECT_NEAR(*result.payload.verticality_deg, 0.0, 1.0);
}

TEST_F(SlotOperatorTest, CompleteTowerSeparatesStructureFromAlignment)
{
  const SlotOperator op(config_.operators.slot);
  const OperatorResult result = op.inspect_cloud(tower(3), base_z_, 30.0, UpFace::PURE_RED);
  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();
  ASSERT_TRUE(result.payload.structurally_complete.has_value());
  EXPECT_TRUE(*result.payload.structurally_complete);
  EXPECT_TRUE(result.payload.alignment_verified);
  EXPECT_TRUE(result.payload.alignment_reason.empty());
  ASSERT_TRUE(result.payload.max_layer_offset_m.has_value());
  EXPECT_NEAR(*result.payload.max_layer_offset_m, 0.0, 0.01);
}

TEST_F(SlotOperatorTest, SmallLayerOffsetsWithinToleranceAreAligned)
{
  const SlotOperator op(config_.operators.slot);
  const OperatorResult result =
    op.inspect_cloud(tower(3, {0.0, 0.005, 0.010}), base_z_, 30.0, UpFace::PURE_RED);
  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();
  EXPECT_TRUE(result.payload.alignment_verified);
}

TEST_F(SlotOperatorTest, LayerOffsetExceedingToleranceIsNotAligned)
{
  const SlotOperator op(config_.operators.slot);
  // 每层同向横移 12 mm：相邻层偏移 12 mm > 10 mm 判据，但整塔总横移 24 mm ->
  // 垂直度 ≈2.2° < 3°，不会触发 LEANING —— 只有 center_tolerance_m 能抓出这种错位。
  const OperatorResult result =
    op.inspect_cloud(tower(3, {0.0, 0.012, 0.024}), base_z_, 30.0, UpFace::PURE_RED);
  EXPECT_EQ(result.truth, TruthValue::FALSE);
  EXPECT_FALSE(result.payload.alignment_verified);
  EXPECT_EQ(result.payload.alignment_reason, "LAYER_OFFSET_EXCEEDED");
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "LAYER_OFFSET_EXCEEDED");
}

TEST_F(SlotOperatorTest, FootprintBeyondBuildZoneRejected)
{
  // 3.5.1/术语 19：投影超出 500×500 建塔处（留 50mm 余量）→ OCCUPIED_OR_INVALID。
  // 两层横移 0.25m：X 跨度 = 0.25 + 0.35 = 0.60 > 0.55。用 AABB 判，不只看中心/单边。
  const SlotOperator op(config_.operators.slot);
  const OperatorResult result =
    op.inspect_cloud(tower(2, {0.0, 0.25}), base_z_, 30.0, UpFace::PURE_RED);
  ASSERT_TRUE(result.payload.state.has_value());
  EXPECT_EQ(*result.payload.state, TowerState::OCCUPIED_OR_INVALID);
  ASSERT_TRUE(result.payload.footprint_m.has_value());
  EXPECT_GT(*result.payload.footprint_m, 0.55);
}

TEST_F(SlotOperatorTest, RotatedFootprintUsesAabbNotObbLongEdge)
{
  // 任务书 9.1：不能用 OBB 自身长边判越界。400×400 方块旋转 45° 时长边仍 400≤550，
  // 但轴对齐包络 = 400·√2 ≈ 566 > 550，已越界 —— 只有 AABB 能抓出。
  const SlotOperator op(config_.operators.slot);
  const Vec3 center{1.2, 0.3, base_z_ + 0.20};
  std::vector<Vec3> cube = nvwa::perception::test_support::cube_points(center, 0.40);
  const double angle = 0.7853981633974483;  // 45°
  for (Vec3 & p : cube) {
    const double x = p.x - center.x;
    const double y = p.y - center.y;
    p.x = center.x + x * std::cos(angle) - y * std::sin(angle);
    p.y = center.y + x * std::sin(angle) + y * std::cos(angle);
  }
  const OperatorResult result = op.inspect_cloud(cube, base_z_, 30.0);
  ASSERT_TRUE(result.payload.footprint_m.has_value());
  EXPECT_GT(*result.payload.footprint_m, 0.55);  // 轴对齐包络已越界（566）
}

TEST_F(SlotOperatorTest, WrongOrderIsDetected)
{
  const SlotOperator op(config_.operators.slot);
  const std::array<double, 3> edges{{0.350, 0.200, 0.350}};
  const std::array<double, 3> bottoms{{0.0, 0.350, 0.550}};
  std::vector<Vec3> points;
  for (std::size_t index = 0; index < edges.size(); ++index) {
    const double center_z = base_z_ + bottoms[index] + edges[index] / 2.0;
    const std::vector<Vec3> cube =
      nvwa::perception::test_support::cube_points(Vec3{1.2, 0.3, center_z}, edges[index]);
    points.insert(points.end(), cube.begin(), cube.end());
  }

  const OperatorResult result = op.inspect_cloud(points, base_z_, 30.0);
  EXPECT_EQ(result.truth, TruthValue::FALSE);
  ASSERT_TRUE(result.payload.state.has_value());
  EXPECT_EQ(*result.payload.state, TowerState::WRONG_ORDER);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "WRONG_ORDER");
}

TEST_F(SlotOperatorTest, VerticalityIsMeasuredNotFaked)
{
  const SlotOperator op(config_.operators.slot);
  const OperatorResult result =
    op.inspect_cloud(tower(3, {0.0, 0.05, 0.10}), base_z_, 30.0, UpFace::PURE_RED);
  EXPECT_TRUE(result.payload.verticality_valid);
  EXPECT_GT(*result.payload.verticality_deg, 2.0);
}

TEST_F(SlotOperatorTest, LeaningTowerIsReported)
{
  const SlotOperator op(config_.operators.slot);
  const OperatorResult result = op.inspect_cloud(tower(3, {0.0, 0.04, 0.08}), base_z_, 30.0);
  EXPECT_EQ(result.truth, TruthValue::FALSE);
  ASSERT_TRUE(result.payload.state.has_value());
  EXPECT_EQ(*result.payload.state, TowerState::LEANING);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "VERTICALITY_EXCEEDED");
}

TEST_F(SlotOperatorTest, FootprintBeyondBuildZoneIsInvalid)
{
  const SlotOperator op(config_.operators.slot);
  const std::vector<Vec3> blob =
    nvwa::perception::test_support::cube_points(Vec3{1.2, 0.3, base_z_ + 0.25}, 0.70);
  const OperatorResult result = op.inspect_cloud(blob, base_z_, 30.0);
  EXPECT_EQ(result.truth, TruthValue::FALSE);
  ASSERT_TRUE(result.payload.state.has_value());
  EXPECT_EQ(*result.payload.state, TowerState::OCCUPIED_OR_INVALID);
}

TEST_F(SlotOperatorTest, InspectLayersUses275mmSecondGap)
{
  const SlotOperator op(config_.operators.slot);
  const nvwa::facts::FitQuality quality =
    nvwa::facts::FitQuality::from_residual(0.0, 0.01, nvwa::facts::SourceLevel::L0_ROI_3D);

  std::vector<OperatorResult> layers;
  for (int index = 0; index < 3; ++index) {
    OperatorResult item;
    item.operator_name = "O_box";
    item.truth = TruthValue::TRUE;
    item.quality = quality;
    item.payload.center =
      Vec3{1.2, 0.3, base_z_ + nvwa::facts::rules::TOWER.center_z(index)};
    layers.push_back(item);
  }

  const OperatorResult result = op.inspect_layers(layers);
  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();
  ASSERT_TRUE(result.payload.state.has_value());
  EXPECT_EQ(*result.payload.state, TowerState::COMPLETE);
  ASSERT_EQ(result.payload.delta_z_m.size(), 2U);
  EXPECT_NEAR(result.payload.delta_z_m[0], 0.350, 1e-6);
  EXPECT_NEAR(result.payload.delta_z_m[1], 0.275, 1e-6);
  ASSERT_EQ(result.payload.expected_delta_z_m.size(), 2U);
  EXPECT_NEAR(result.payload.expected_delta_z_m[1], 0.275, 1e-6);
}

TEST_F(SlotOperatorTest, InspectLayersFlagsSpacingMismatch)
{
  const SlotOperator op(config_.operators.slot);
  const nvwa::facts::FitQuality quality =
    nvwa::facts::FitQuality::from_residual(0.0, 0.01, nvwa::facts::SourceLevel::L0_ROI_3D);

  std::vector<OperatorResult> layers;
  const std::vector<double> heights{0.0, 0.35, 0.65};  // 第二段只有 0.30（应为 0.275+0.35）
  for (std::size_t index = 0; index < heights.size(); ++index) {
    OperatorResult item;
    item.operator_name = "O_box";
    item.truth = TruthValue::TRUE;
    item.quality = quality;
    item.payload.center = Vec3{1.2, 0.3, base_z_ + heights[index] + 0.175};
    layers.push_back(item);
  }

  const OperatorResult result = op.inspect_layers(layers);
  EXPECT_EQ(result.truth, TruthValue::FALSE);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "LAYER_SPACING_MISMATCH");
}

// ---------------------------------------------------------------------------
// O_hole / O_ball / O_tag
// ---------------------------------------------------------------------------
TEST_F(OperatorTest, HoleRequiresSteepView)
{
  const HoleOperator op(config_.operators.hole);
  const double radius = nvwa::facts::rules::FIELD.central_base_hole_radius_m();
  const std::vector<Vec3> rim =
    nvwa::perception::test_support::circle_points(Vec3{1.0, 0.0, 1.7}, radius);

  EXPECT_EQ(op.fit(rim, 60.0).truth, TruthValue::UNKNOWN);
  const OperatorResult good = op.fit(rim, 10.0);
  ASSERT_EQ(good.truth, TruthValue::TRUE) << good.to_json();
  EXPECT_NEAR(*good.payload.radius_m, radius, 0.003);
}

TEST_F(OperatorTest, BallFitIsOutlierRobust)
{
  const BallOperator op(config_.operators.ball);
  const double radius = nvwa::facts::rules::STONE_DIAMETER_M / 2.0;
  const Vec3 centre{1.0, 0.2, 0.9 + radius};
  std::vector<Vec3> points = nvwa::perception::test_support::sphere_points(centre, radius);
  const std::size_t outliers = points.size() / 3;
  for (std::size_t index = 0; index < outliers; ++index) {
    const double angle = static_cast<double>(index);
    points.push_back(Vec3{1.0 + 0.18 * std::cos(angle), 0.2 + 0.18 * std::sin(angle), 0.9});
  }

  const OperatorResult result = op.fit(points);
  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();
  EXPECT_NEAR(result.payload.center->x, centre.x, 0.01);
  EXPECT_NEAR(result.payload.center->z, centre.z, 0.01);
  EXPECT_GT(*result.payload.inlier_ratio, 0.5);
}

TEST_F(OperatorTest, BallRejectsWrongRadius)
{
  const BallOperator op(config_.operators.ball);
  const std::vector<Vec3> points =
    nvwa::perception::test_support::sphere_points(Vec3{1.0, 0.2, 0.5}, 0.06);
  EXPECT_NE(op.fit(points).truth, TruthValue::TRUE);
}

TEST_F(OperatorTest, LogoIsL2OnlyAndRejectsStaleOrLowConfidence)
{
  const LogoOperator op(config_.operators.logo);
  const OperatorResult invisible = op.validate("MEIC_logo", std::nullopt, std::nullopt, std::nullopt);
  EXPECT_EQ(invisible.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(invisible.reason.has_value());
  EXPECT_EQ(invisible.reason->code, "LOGO_NOT_LOCALIZABLE");

  const nvwa::facts::Pose3 pose{Vec3{1.0, 0.0, 0.5}, 0.0, 0.0, 0.0, "base_link"};
  const OperatorResult good = op.validate("MEIC_logo", pose, 0.95, 20.0);
  ASSERT_EQ(good.truth, TruthValue::TRUE) << good.to_json();
  EXPECT_EQ(good.source_level(), nvwa::facts::SourceLevel::L2_SINGLE_3D);
  // L2 不允许用于精放：bbox 测距只能用来走近。
  EXPECT_FALSE(nvwa::facts::allows_precise_placement(good.source_level()));

  const OperatorResult bad = op.validate("MEIC_logo", pose, 0.50, 20.0);
  EXPECT_EQ(bad.truth, TruthValue::FALSE);
  ASSERT_TRUE(bad.reason.has_value());
  EXPECT_EQ(bad.reason->code, "LOGO_SCORE_BELOW_THRESHOLD");

  const OperatorResult stale = op.validate("MEIC_logo", pose, 0.95, 300.0);
  EXPECT_EQ(stale.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(stale.reason.has_value());
  EXPECT_EQ(stale.reason->code, "LOGO_STALE");
}

// ---------------------------------------------------------------------------
// O_slot：建塔处**整个投影**的包含判定（3.5.1）
//
// footprint_m 是标量，只说"物体有多宽/离中心多远"，说不出"整个投影是否都在
// 500×500 之内"。以下用例覆盖中心在内但角越界、旋转件越界、余量落在不确定度内
// 必须 UNKNOWN 等情形。
// ---------------------------------------------------------------------------
namespace
{
// 一个实心方块的采样点：xy 按 yaw 旋转，z 覆盖 [z0, z0+height] 的若干层。
std::vector<Vec3> footprint_square(
  double cx, double cy, double edge, double z0, double height = 0.35, double yaw_rad = 0.0)
{
  std::vector<Vec3> points;
  const int n = 15;
  const int levels = 4;
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      const double lx = (static_cast<double>(i) / (n - 1) - 0.5) * edge;
      const double ly = (static_cast<double>(j) / (n - 1) - 0.5) * edge;
      for (int k = 0; k < levels; ++k) {
        const double z = z0 + height * (static_cast<double>(k) / (levels - 1));
        points.push_back(Vec3{cx + c * lx - s * ly, cy + s * lx + c * ly, z});
      }
    }
  }
  return points;
}
}  // namespace

TEST_F(SlotOperatorTest, EntireFootprintInsideBuildZone)
{
  const SlotOperator op(config_.operators.slot);
  const OperatorResult result =
    op.inspect_cloud(footprint_square(0.0, 0.0, 0.35, base_z_), base_z_, 30.0, UpFace::UNKNOWN, Vec3{0.0, 0.0, 0.0});
  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();
  EXPECT_EQ(result.payload.containment, nvwa::perception::ContainmentState::INSIDE);
  ASSERT_TRUE(result.payload.containment_clearance_m.has_value());
  EXPECT_GT(*result.payload.containment_clearance_m, 0.0);
}

TEST_F(SlotOperatorTest, CenterInsideButCornerOutsideIsRejected)
{
  // 中心在塔位内，但 350mm 方块整体偏移 200mm：包络仍只有 350mm（旧判据看不出），
  // 而角已经越过 ±250mm 边界。
  const SlotOperator op(config_.operators.slot);
  const OperatorResult result =
    op.inspect_cloud(footprint_square(0.20, 0.0, 0.35, base_z_), base_z_, 30.0, UpFace::UNKNOWN, Vec3{0.0, 0.0, 0.0});
  ASSERT_TRUE(result.payload.containment_clearance_m.has_value()) << result.to_json();
  EXPECT_LT(*result.payload.containment_clearance_m, 0.0);
  EXPECT_EQ(result.payload.containment, nvwa::perception::ContainmentState::OUTSIDE);
  ASSERT_TRUE(result.payload.state.has_value());
  EXPECT_EQ(*result.payload.state, TowerState::OCCUPIED_OR_INVALID);
}

TEST_F(SlotOperatorTest, RotatedObjectOutsideBuildZone)
{
  // 350mm 方块转 45°：半对角 247mm，偏移 120mm 后包络 367mm > 250mm。
  const SlotOperator op(config_.operators.slot);
  const OperatorResult result = op.inspect_cloud(
    footprint_square(0.12, 0.0, 0.35, base_z_, 0.35, 3.14159265358979 / 4.0), base_z_, 30.0, UpFace::UNKNOWN, Vec3{0.0, 0.0, 0.0});
  ASSERT_TRUE(result.payload.containment_clearance_m.has_value()) << result.to_json();
  EXPECT_EQ(result.payload.containment, nvwa::perception::ContainmentState::OUTSIDE);
}

TEST_F(SlotOperatorTest, PlacementNearBoundaryStaysUnknown)
{
  // 余量 5mm，落在 ±10mm 不确定度内：不许判 INSIDE，也不许直接判越界。
  const SlotOperator op(config_.operators.slot);
  const OperatorResult result =
    op.inspect_cloud(footprint_square(0.07, 0.0, 0.35, base_z_), base_z_, 30.0, UpFace::UNKNOWN, Vec3{0.0, 0.0, 0.0});
  ASSERT_TRUE(result.payload.containment_clearance_m.has_value()) << result.to_json();
  EXPECT_LT(std::fabs(*result.payload.containment_clearance_m), 0.010);
  EXPECT_EQ(result.payload.containment, nvwa::perception::ContainmentState::UNKNOWN);
  EXPECT_EQ(result.payload.containment_reason, "CLEARANCE_WITHIN_UNCERTAINTY");
}

TEST_F(SlotOperatorTest, ZoneCenterTranslatesFootprintIntoZoneFrame)
{
  // 同一份 base_link 点：不给塔位中心时判越界；给了中心后落在界内。
  // 这条用例防的是"点在世界系、判据在塔位系"的静默错位。
  const SlotOperator op(config_.operators.slot);
  const std::vector<Vec3> points = footprint_square(0.30, 0.0, 0.35, base_z_);

  // 不给塔位中心：算子不知道边界在哪，只能保持 UNKNOWN，绝不默认"在界内"。
  const OperatorResult without_center = op.inspect_cloud(points, base_z_, 30.0);
  EXPECT_EQ(without_center.payload.containment, nvwa::perception::ContainmentState::UNKNOWN);
  EXPECT_EQ(without_center.payload.containment_reason, "ZONE_CENTER_UNKNOWN");
  EXPECT_FALSE(without_center.payload.containment_clearance_m.has_value());

  const OperatorResult with_center =
    op.inspect_cloud(points, base_z_, 30.0, UpFace::UNKNOWN, Vec3{0.30, 0.0, 0.0});
  ASSERT_TRUE(with_center.payload.containment_clearance_m.has_value());
  EXPECT_EQ(with_center.payload.containment, nvwa::perception::ContainmentState::INSIDE);
}
}  // namespace
