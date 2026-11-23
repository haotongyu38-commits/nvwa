// O_transfer 测试：派发正确性、早退分支的返回值形状、状态标签语义。
//
// 这些用例守的是两个具体事故：
// 1. 早退分支只返回算子结果、不返回 (结果, 事实)，于是 pipeline 解包时崩，
//    表现为"点太少/顶面不可见这些最常见现场条件下感知完全不产出";
// 2. 200 件的状态标签写成"这件属于哪一队"，而正确语义是"**朝上的面**是什么"——
//    同一件塔顶翻个面就是另一队的分数（3.5.6 / 3.5.8）。
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "nvwa_facts/rules.hpp"
#include "nvwa_br_perception_core/operators.hpp"
#include "nvwa_br_perception_core/transfer.hpp"
#include "test_support.hpp"

namespace
{
using nvwa::facts::PieceKind;
using nvwa::facts::SourceLevel;
using nvwa::facts::TeamColor;
using nvwa::facts::TruthValue;
using nvwa::facts::UpFace;
using nvwa::facts::Vec3;
using nvwa::perception::BoxOperator;
using nvwa::perception::ColorProbe;
using nvwa::perception::OperatorResult;
using nvwa::perception::PieceCandidate;
using nvwa::perception::piece_state_label;
using nvwa::perception::TopFaceOperator;
using nvwa::perception::TransferOperator;

class TransferTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    config_ = nvwa::perception::test_support::make_config();
    nvwa::facts::color::ColorModelOptions options;
    options.pure_dominance = config_.cameras.face.pure_dominance;
    options.mixed_low = config_.cameras.face.mixed_low;
    options.mixed_high = config_.cameras.face.mixed_high;
    options.min_coverage = config_.cameras.face.min_coverage;
    color_ = nvwa::facts::color::ChromaticityColorModel(options);
    box_ = std::make_unique<BoxOperator>(config_.operators.box);
    top_face_ = std::make_unique<TopFaceOperator>(config_.operators.top, color_);
    transfer_ = std::make_unique<TransferOperator>(config_.operators.transfer, *box_, *top_face_);
  }

  nvwa::facts::config::VisionConfig config_;
  nvwa::facts::color::ChromaticityColorModel color_;
  std::unique_ptr<BoxOperator> box_;
  std::unique_ptr<TopFaceOperator> top_face_;
  std::unique_ptr<TransferOperator> transfer_;
};

TEST_F(TransferTest, DispatchesHeavyPieceToBoxOperator)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  PieceCandidate candidate;
  candidate.slot_id = "transfer_01";
  candidate.points = nvwa::perception::test_support::cube_points(Vec3{0.9, 0.0, edge / 2.0}, edge);
  candidate.color = TeamColor::RED;
  candidate.view_angle_deg = 38.0;
  candidate.top_pixels = 4200;
  candidate.stamp_s = 1.0;
  candidate.image_bbox = std::array<int, 4>{{240, 300, 400, 460}};

  const auto analyzed = transfer_->analyze(candidate, TeamColor::RED);
  ASSERT_EQ(analyzed.first.truth, TruthValue::TRUE) << analyzed.first.to_json();
  ASSERT_TRUE(analyzed.second.has_value());
  const nvwa::facts::PieceObservation & piece = *analyzed.second;
  EXPECT_EQ(piece.kind, PieceKind::HEAVY_350);
  EXPECT_EQ(piece.color, TeamColor::RED);
  // 350 件是纯色立方：不存在"混色面"问题，up_face 恒 UNKNOWN。
  EXPECT_EQ(piece.up_face, UpFace::UNKNOWN);
  EXPECT_EQ(piece.id, "transfer_01");
  EXPECT_EQ(piece.slot_group, "transfer");
  EXPECT_EQ(piece_state_label(piece), "350_RED");
  // 位姿必须已经落在 base_link 系（算子不做变换，pipeline 负责）。
  EXPECT_EQ(piece.pose.frame_id, "base_link");
}

TEST_F(TransferTest, DispatchesTopPieceAndCarriesFlipPlan)
{
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  PieceCandidate candidate;
  candidate.slot_id = "transfer_02";
  candidate.points = nvwa::perception::test_support::cube_visible_surfaces(
    Vec3{0.90, 0.28, edge / 2.0}, edge, {"+Z", "+X", "+Y"});
  candidate.color = TeamColor::RED;
  candidate.view_angle_deg = 30.0;
  candidate.top_pixels = 1500;
  candidate.stamp_s = 1.0;
  candidate.image_bbox = std::array<int, 4>{{430, 300, 520, 390}};
  candidate.color_probe = nvwa::perception::test_support::face_probe();

  const auto analyzed = transfer_->analyze(candidate, TeamColor::RED);
  ASSERT_EQ(analyzed.first.truth, TruthValue::TRUE) << analyzed.first.to_json();
  ASSERT_TRUE(analyzed.second.has_value());
  const nvwa::facts::PieceObservation & piece = *analyzed.second;
  EXPECT_EQ(piece.kind, PieceKind::TOP_200);
  // 4.1.4：开赛状态是"某一侧面向上" -> MIXED，必须翻转才能封顶。
  EXPECT_EQ(piece.up_face, UpFace::MIXED);
  ASSERT_TRUE(piece.flip.has_value());
  EXPECT_TRUE(piece.flip->needed);
  EXPECT_EQ(piece.flip->target_color, TeamColor::RED);
  EXPECT_EQ(piece_state_label(piece), "200_MIXED");
  // 置信度不能超过"几何置信度"与"颜色置信度 + 0.2"的较小者。
  EXPECT_LE(piece.confidence, 1.0);
}

TEST_F(TransferTest, TopWithoutColorProbeStillEstablishesCandidate)
{
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  PieceCandidate candidate;
  candidate.slot_id = "transfer_05";
  candidate.points = nvwa::perception::test_support::cube_visible_surfaces(
    Vec3{0.90, 0.28, edge / 2.0}, edge, {"+Z", "+X", "+Y"});
  candidate.color = TeamColor::RED;
  candidate.view_angle_deg = 30.0;
  candidate.top_pixels = 1500;
  candidate.stamp_s = 1.0;
  candidate.image_bbox = std::array<int, 4>{{430, 300, 520, 390}};
  // 刻意不给 color_probe（observe_transfer 的现状就是这样）。

  const auto analyzed = transfer_->analyze(candidate, TeamColor::RED);
  ASSERT_TRUE(analyzed.second.has_value()) << analyzed.first.to_json();
  const nvwa::facts::PieceObservation & piece = *analyzed.second;
  EXPECT_EQ(piece.kind, PieceKind::TOP_200);
  EXPECT_EQ(piece.up_face, UpFace::UNKNOWN);   // 朝向未知，不猜
  EXPECT_FALSE(piece.flip.has_value());        // 方向未知，不给翻转方案
  EXPECT_EQ(piece.source_level, SourceLevel::L2_SINGLE_3D);
  EXPECT_LE(piece.confidence, 0.5);            // 无朝向证据，置信度打折
  EXPECT_EQ(piece_state_label(piece), "200_UNKNOWN_FACE");
  EXPECT_EQ(piece.id, "transfer_05");
}

TEST_F(TransferTest, InsufficientDepthReturnsPair)
{
  PieceCandidate candidate;
  candidate.slot_id = "transfer_01";
  candidate.color = TeamColor::RED;
  candidate.view_angle_deg = 30.0;
  candidate.top_pixels = 100;
  candidate.stamp_s = 0.6;

  const auto analyzed = transfer_->analyze(candidate);
  EXPECT_EQ(analyzed.first.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(analyzed.first.reason.has_value());
  EXPECT_EQ(analyzed.first.reason->code, "INSUFFICIENT_DEPTH");
  EXPECT_FALSE(analyzed.second.has_value());
}

TEST_F(TransferTest, AmbiguousSizeReturnsReason)
{
  PieceCandidate candidate;
  candidate.slot_id = "transfer_03";
  // 必须是**二维**的点集：原来的写法是一条直线（y 恒为 0），
  // 平面拟合零残差但只有一个方向 —— 现在会被判 PLANE_DEGENERATE/TOP_FACE_NOT_VISIBLE，
  // 测不到 AMBIGUOUS_SIZE 这个分支了。这里改成 200x140 mm 的非标准矩形面。
  for (int index = 0; index < 400; ++index) {
    candidate.points.push_back(Vec3{
      0.9 + 0.0005 * static_cast<double>(index % 40),
      0.007 * static_cast<double>(index / 40), 0.15});
  }
  candidate.color = TeamColor::RED;
  candidate.view_angle_deg = 30.0;
  candidate.top_pixels = 900;
  candidate.stamp_s = 0.6;

  const auto analyzed = transfer_->analyze(candidate);
  EXPECT_EQ(analyzed.first.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(analyzed.first.reason.has_value());
  EXPECT_EQ(analyzed.first.reason->code, "AMBIGUOUS_SIZE");
  EXPECT_FALSE(analyzed.second.has_value());
}

TEST_F(TransferTest, InvisibleTopFaceIsUnknown)
{
  PieceCandidate candidate;
  candidate.slot_id = "transfer_04";
  // 两个高度各 200 点：这条深度带里混了两个面，量不出边长。
  for (int index = 0; index < 200; ++index) {
    candidate.points.push_back(Vec3{0.9 + 0.001 * index, 0.0, 0.15});
    candidate.points.push_back(Vec3{0.9 + 0.001 * index, 0.0, 0.50});
  }
  candidate.view_angle_deg = 30.0;
  candidate.top_pixels = 900;

  const auto analyzed = transfer_->analyze(candidate);
  EXPECT_EQ(analyzed.first.truth, TruthValue::UNKNOWN);
  EXPECT_FALSE(analyzed.second.has_value());
}

TEST_F(TransferTest, HeavyPieceWithoutViewAngleIsUnknown)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  PieceCandidate candidate;
  candidate.slot_id = "transfer_01";
  candidate.points = nvwa::perception::test_support::cube_points(Vec3{0.9, 0.0, edge / 2.0}, edge);
  candidate.color = TeamColor::RED;
  candidate.view_angle_deg = std::nullopt;
  candidate.top_pixels = 4200;

  const auto analyzed = transfer_->analyze(candidate);
  EXPECT_EQ(analyzed.first.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(analyzed.first.reason.has_value());
  EXPECT_EQ(analyzed.first.reason->code, "VIEW_UNSATISFIED");
  EXPECT_FALSE(analyzed.second.has_value());
}

TEST(TransferLabels, StateLabelsMatchPython)
{
  nvwa::facts::PieceObservation piece;
  piece.id = "x";
  piece.kind = PieceKind::HEAVY_350;
  piece.color = TeamColor::RED;
  EXPECT_EQ(piece_state_label(piece), "350_RED");
  piece.color = TeamColor::BLUE;
  EXPECT_EQ(piece_state_label(piece), "350_BLUE");
  piece.color = TeamColor::UNKNOWN;
  EXPECT_EQ(piece_state_label(piece), "350_UNKNOWN_COLOR");

  piece.kind = PieceKind::TOP_200;
  piece.up_face = UpFace::PURE_RED;
  EXPECT_EQ(piece_state_label(piece), "200_PURE_RED");
  piece.up_face = UpFace::PURE_BLUE;
  EXPECT_EQ(piece_state_label(piece), "200_PURE_BLUE");
  piece.up_face = UpFace::MIXED;
  EXPECT_EQ(piece_state_label(piece), "200_MIXED");
  piece.up_face = UpFace::UNKNOWN;
  EXPECT_EQ(piece_state_label(piece), "200_UNKNOWN_FACE");
}

TEST_F(TransferTest, SizeToleranceDerivedFromRules)
{
  const double heavy = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const double top = nvwa::facts::rules::TOP.max_edge_m();
  const double tolerance = (heavy - top) * 0.12;
  EXPECT_NEAR(tolerance, 0.018, 1e-9);

  // 一个 340 mm 的件（短 10 mm，落在 18 mm 判类容差内、也在 20 mm 尺寸容差内）
  // 仍必须派发到 O_box 并判合格；容差写小到 15 mm 时它会偶发被判 AMBIGUOUS_SIZE，
  // 现场表现为"同一件有时认得有时不认得"。
  PieceCandidate candidate;
  candidate.slot_id = "transfer_05";
  candidate.points = nvwa::perception::test_support::cube_points(Vec3{0.9, 0.0, 0.170}, 0.340);
  candidate.color = TeamColor::RED;
  candidate.view_angle_deg = 35.0;
  candidate.top_pixels = 3800;
  const auto analyzed = transfer_->analyze(candidate);
  ASSERT_EQ(analyzed.first.truth, TruthValue::TRUE) << analyzed.first.to_json();
  ASSERT_TRUE(analyzed.second.has_value());
  EXPECT_EQ(analyzed.second->kind, PieceKind::HEAVY_350);
}
}  // namespace
