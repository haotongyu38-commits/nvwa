// 编排层测试：五条不变量（I1–I5）与世界状态表的行为。
//
// 这些是最容易"看起来对但其实没生效"的检查，所以每条都针对一个具体的失效方式：
// * I1 若改成"信任调用方自报的静止时长"，默认 0.0 -> 永远 UNKNOWN（等于把不变量关掉）。
//   所以这里断言"喂了静止位姿才放行、不喂就 UNKNOWN"。
// * I2 若只写在文档里而不落在数据上，消费方就得各自检查年龄。这里断言超龄的位姿
//   **在数据上**被降级（confidence=0、source_level=L3）。
// * I4 UNKNOWN 不能因为"表里没这个槽"就抛异常，也不能被当成 EMPTY。
// * I5 UNKNOWN 不能降格成"预期失败"（那会诱导行为树重放一层）。
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "nvwa_facts/rules.hpp"
#include "nvwa_br_perception_core/operators.hpp"
#include "nvwa_br_perception_core/layer_alignment.hpp"
#include "nvwa_br_perception_core/pipeline.hpp"
#include "nvwa_br_perception_core/transfer.hpp"
#include "test_support.hpp"

namespace
{
using nvwa::facts::PieceKind;
using nvwa::facts::SlotGroup;
using nvwa::facts::SourceLevel;
using nvwa::facts::TeamColor;
using nvwa::facts::TowerState;
using nvwa::facts::TruthValue;
using nvwa::facts::UpFace;
using nvwa::facts::Vec3;
using nvwa::perception::PieceCandidate;
using nvwa::perception::VisionPipeline;

double heavy_candidate_x(double x, double y, double stamp, const std::string & slot_id,
                         PieceCandidate * out)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  out->slot_id = slot_id;
  out->points = nvwa::perception::test_support::cube_points(Vec3{x, y, edge / 2.0}, edge);
  out->color = TeamColor::RED;
  out->view_angle_deg = 38.0;
  out->top_pixels = 4200;
  out->stamp_s = stamp;
  out->image_bbox = std::array<int, 4>{{240, 300, 400, 460}};
  return edge;
}

// ---------------------------------------------------------------------------
// I1：观测即静止 —— 由视觉自己量，不接受自报
// ---------------------------------------------------------------------------
TEST(Stationarity, NoPoseMeansNotStationary)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  EXPECT_DOUBLE_EQ(pipeline.stationarity().stationary_for(1.0), 0.0);
  EXPECT_FALSE(pipeline.stationarity().is_stationary(1.0));
}

TEST(Stationarity, MovingBaseResetsTimer)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  pipeline.update_base_pose(nvwa::perception::test_support::base_pose(0.0, 0.0, 0.0), 0.0);
  EXPECT_NEAR(pipeline.stationarity().stationary_for(0.5), 0.5, 1e-9);
  pipeline.update_base_pose(nvwa::perception::test_support::base_pose(0.10, 0.0, 0.0), 0.5);
  EXPECT_NEAR(pipeline.stationarity().stationary_for(0.6), 0.1, 1e-9);
}

TEST(Stationarity, RotationAlsoResetsTimer)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  pipeline.update_base_pose(nvwa::perception::test_support::base_pose(0.0, 0.0, 0.0), 0.0);
  pipeline.update_base_pose(
    nvwa::perception::test_support::base_pose(0.0, 0.0, 5.0 * M_PI / 180.0), 0.5);
  EXPECT_NEAR(pipeline.stationarity().stationary_for(0.6), 0.1, 1e-9);
}

TEST(PipelineI1, TransferBeforeStaticWindowIsUnknown)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  pipeline.update_base_pose(nvwa::perception::test_support::base_pose(0.0, 0.0, 0.0), 0.0);
  const double now = 0.10;  // < 0.30
  PieceCandidate candidate;
  heavy_candidate_x(0.90, 0.0, now, "transfer_01", &candidate);

  const auto observed = pipeline.observe_transfer({candidate}, now);
  EXPECT_TRUE(observed.first.empty());
  ASSERT_EQ(observed.second.size(), 1U);
  EXPECT_EQ(observed.second[0].truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(observed.second[0].reason.has_value());
  EXPECT_EQ(observed.second[0].reason->code, "NOT_STATIC");
  EXPECT_EQ(pipeline.world().get(SlotGroup::TRANSFER, "transfer_01", now).state, "UNKNOWN");
}

TEST(PipelineI1, TransferAfterStaticWindowProducesFact)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline, 0.60);
  PieceCandidate candidate;
  heavy_candidate_x(0.90, 0.0, now, "transfer_01", &candidate);

  const auto observed = pipeline.observe_transfer({candidate}, now);
  ASSERT_EQ(observed.second.size(), 1U);
  EXPECT_EQ(observed.second[0].truth, TruthValue::TRUE) << observed.second[0].to_json();
  ASSERT_EQ(observed.first.size(), 1U);
  EXPECT_EQ(observed.first[0].id, "transfer_01");

  const nvwa::facts::SlotRecord record =
    pipeline.world().get(SlotGroup::TRANSFER, "transfer_01", now);
  EXPECT_NE(record.state.find("350"), std::string::npos) << record.state;
}

TEST(PipelineI1, TransferRespectsMaxComponents)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  std::vector<PieceCandidate> candidates;
  const int total = pipeline.config().operators.transfer.max_components + 3;
  for (int index = 0; index < total; ++index) {
    PieceCandidate candidate;
    heavy_candidate_x(
      0.90 + 0.40 * index, 0.0, now, "transfer_0" + std::to_string(index), &candidate);
    candidates.push_back(candidate);
  }
  const auto observed = pipeline.observe_transfer(candidates, now);
  EXPECT_EQ(
    static_cast<int>(observed.second.size()), pipeline.config().operators.transfer.max_components);
}

// ---------------------------------------------------------------------------
// I2：位姿龄期超限 -> 数据本身降级
// ---------------------------------------------------------------------------
TEST(PipelineI2, StalePieceIsDowngraded)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  PieceCandidate candidate;
  heavy_candidate_x(0.90, 0.0, now, "transfer_01", &candidate);
  pipeline.observe_transfer({candidate}, now);

  const nvwa::facts::PerceptionSnapshot fresh = pipeline.snapshot(now);
  ASSERT_EQ(fresh.pieces.size(), 1U);
  EXPECT_EQ(fresh.pieces[0].source_level, SourceLevel::L0_ROI_3D);
  EXPECT_TRUE(fresh.pieces[0].graspable());

  const nvwa::facts::PerceptionSnapshot stale =
    pipeline.snapshot(now + pipeline.config().pose_max_age_s + 0.05);
  ASSERT_EQ(stale.pieces.size(), 1U);
  EXPECT_EQ(stale.pieces[0].source_level, SourceLevel::L3_PRIOR);
  EXPECT_DOUBLE_EQ(stale.pieces[0].confidence, 0.0);
  EXPECT_FALSE(stale.pieces[0].graspable());  // 过期位姿不得被当作可抓
}

// I2 的完整生命周期：可信 -> 过期不可抓 -> 新观测重新可信。
// 只测"过期"会掩盖"过期后永远回不来"，只测"成功"会掩盖"过期了还能抓"。
// 行为树在任意时刻发请求，所以这两端都必须钉死。
TEST(PipelineI2, FactExpiresAfterBudgetThenRecoversWithNewFrame)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  const double budget = pipeline.config().pose_max_age_s;

  PieceCandidate candidate;
  heavy_candidate_x(0.90, 0.0, now, "transfer_01", &candidate);
  pipeline.observe_transfer({candidate}, now);

  const nvwa::facts::PerceptionSnapshot inside = pipeline.snapshot(now + budget * 0.8);
  ASSERT_EQ(inside.pieces.size(), 1U);
  EXPECT_TRUE(inside.pieces[0].graspable()) << "预算之内不得被判过期";

  const nvwa::facts::PerceptionSnapshot outside = pipeline.snapshot(now + budget + 0.05);
  ASSERT_EQ(outside.pieces.size(), 1U);
  EXPECT_FALSE(outside.pieces[0].graspable()) << "超出预算必须不可抓，不允许为了方便测试而放宽";

  // 新观测必须能重新建立可信事实：过期是"这条事实过期了"，不是"这个槽被拉黑"。
  const double later = now + 0.5;
  PieceCandidate fresh;
  heavy_candidate_x(0.90, 0.0, later, "transfer_01", &fresh);
  pipeline.observe_transfer({fresh}, later);
  const nvwa::facts::PerceptionSnapshot recovered = pipeline.snapshot(later);
  ASSERT_EQ(recovered.pieces.size(), 1U);
  EXPECT_EQ(recovered.pieces[0].source_level, SourceLevel::L0_ROI_3D);
  EXPECT_TRUE(recovered.pieces[0].graspable()) << "新帧必须能重新建立可信事实";
}

// ---------------------------------------------------------------------------
// 世界状态表：TTL 过期、拒绝倒灌、未知槽不抛异常
// ---------------------------------------------------------------------------
TEST(WorldState, TtlExpiryDowngradesSourceLevel)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  PieceCandidate candidate;
  heavy_candidate_x(0.90, 0.0, now, "transfer_01", &candidate);
  pipeline.observe_transfer({candidate}, now);

  const nvwa::facts::SlotRecord live =
    pipeline.world().get(SlotGroup::TRANSFER, "transfer_01", now);
  EXPECT_EQ(live.source_level, SourceLevel::L0_ROI_3D);

  const nvwa::facts::SlotRecord expired =
    pipeline.world().get(SlotGroup::TRANSFER, "transfer_01", now + 6.0);
  EXPECT_EQ(expired.state, "UNKNOWN");
  EXPECT_EQ(expired.source_level, SourceLevel::L3_PRIOR);
  EXPECT_DOUBLE_EQ(expired.confidence, 0.0);
  EXPECT_NE(expired.detail.find("TTL_EXPIRED"), std::string::npos);
}

TEST(WorldState, OlderObservationIsRejected)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  PieceCandidate candidate;
  heavy_candidate_x(0.90, 0.0, now, "transfer_01", &candidate);
  pipeline.observe_transfer({candidate}, now);
  const std::string before =
    pipeline.world().get(SlotGroup::TRANSFER, "transfer_01", now).state;

  nvwa::facts::SlotRecord stale;
  stale.group = "transfer";
  stale.slot_id = "transfer_01";
  stale.state = "STALE";
  stale.confidence = 0.9;
  stale.stamp_s = now - 1.0;
  stale.source_level = SourceLevel::L0_ROI_3D;
  stale.ttl_s = 5.0;
  stale.detail = "stale";
  EXPECT_FALSE(pipeline.mutable_world().update(stale));
  EXPECT_EQ(pipeline.world().get(SlotGroup::TRANSFER, "transfer_01", now).state, before);
}

TEST(WorldState, UnknownSlotReturnsRecord)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const nvwa::facts::SlotRecord record = pipeline.world().get("transfer", "does_not_exist", 1.0);
  EXPECT_EQ(record.state, "UNKNOWN");
  EXPECT_EQ(record.detail, "UNREGISTERED");
}

TEST(WorldState, EmptyRequiresExplicitConfidence)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  EXPECT_THROW(
    pipeline.observe_empty(SlotGroup::TRANSFER, "transfer_01", 1.0, 1.5),
    std::invalid_argument);
  pipeline.observe_empty(SlotGroup::TRANSFER, "transfer_01", 1.0, 0.9);
  EXPECT_EQ(pipeline.world().get(SlotGroup::TRANSFER, "transfer_01", 1.0).state, "EMPTY");
}

TEST(WorldState, SlotsArePreregistered)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  for (const auto & entry : pipeline.config().world_slots) {
    for (const std::string & slot_id : entry.second) {
      const nvwa::facts::SlotRecord record = pipeline.world().get(entry.first, slot_id, 0.0);
      EXPECT_EQ(record.state, "UNKNOWN") << entry.first << "/" << slot_id;
      EXPECT_EQ(record.detail, "UNOBSERVED") << entry.first << "/" << slot_id;
    }
  }
  for (const nvwa::facts::TowerSlot & tower : pipeline.config().towers) {
    const nvwa::facts::SlotRecord record =
      pipeline.world().get(SlotGroup::TOWER, tower.id, 0.0);
    EXPECT_EQ(record.state, "UNKNOWN") << tower.id;
  }
}

// ---------------------------------------------------------------------------
// O_slot 落表、I5 预测校验、保护法则
// ---------------------------------------------------------------------------
TEST(PipelineTower, CompleteTowerIsRecorded)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  const nvwa::perception::OperatorResult result = pipeline.observe_tower(
    "l1_public_1", nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
    UpFace::PURE_RED);
  ASSERT_EQ(result.truth, TruthValue::TRUE) << result.to_json();

  EXPECT_EQ(
    pipeline.world().get(SlotGroup::TOWER, "l1_public_1", now).state,
    nvwa::facts::to_string(TowerState::COMPLETE));

  const nvwa::facts::PerceptionSnapshot snapshot = pipeline.snapshot(now);
  const nvwa::facts::TowerObservation * tower = snapshot.tower("l1_public_1");
  ASSERT_NE(tower, nullptr);
  EXPECT_EQ(tower->top_face, UpFace::PURE_RED);
  EXPECT_EQ(tower->is_whole_tower_of(), TeamColor::RED);
}

TEST(PipelineTower, WrongOrderIsRecordedAsFalse)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  const double base_z = nvwa::facts::rules::FIELD.l1_build_floor_z_m();
  std::vector<Vec3> points;
  const std::array<double, 3> edges{{0.350, 0.200, 0.350}};
  const std::array<double, 3> bottoms{{0.0, 0.350, 0.550}};
  for (std::size_t index = 0; index < edges.size(); ++index) {
    const std::vector<Vec3> cube = nvwa::perception::test_support::cube_points(
      Vec3{1.2, 0.3, base_z + bottoms[index] + edges[index] / 2.0}, edges[index]);
    points.insert(points.end(), cube.begin(), cube.end());
  }
  const nvwa::perception::OperatorResult result =
    pipeline.observe_tower("l1_private_1", points, 30.0, now);
  EXPECT_EQ(result.truth, TruthValue::FALSE);
  EXPECT_EQ(
    pipeline.world().get(SlotGroup::TOWER, "l1_private_1", now).state,
    nvwa::facts::to_string(TowerState::WRONG_ORDER));
  // FALSE 的塔不进事实集合（避免被当成"可继续叠层"的塔）。
  EXPECT_EQ(pipeline.snapshot(now).tower("l1_private_1"), nullptr);
}

TEST(PipelineI5, VerifyPredictionTrueFalseAndUnknown)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  const nvwa::facts::FitQuality quality =
    nvwa::facts::FitQuality::from_residual(0.0, 0.01, SourceLevel::L0_ROI_3D);

  nvwa::perception::OperatorResult good;
  good.operator_name = "O_slot";
  good.truth = TruthValue::TRUE;
  good.quality = quality;
  good.payload.state = TowerState::STACK_READY;
  good.payload.delta_z_m = {0.350};
  good.payload.layers = {"BOX", "BOX"};
  // A1：验证必须带"动作完成时刻"，且观测必须晚于它。
  good.stamp_s = now;
  EXPECT_EQ(
    pipeline.verify_prediction(
      "t1", now, nvwa::facts::to_string(TowerState::STACK_READY), {0.350}, good, 0.010,
      now - 0.5),
    TruthValue::TRUE);

  nvwa::perception::OperatorResult bad = good;
  bad.payload.delta_z_m = {0.380};  // 层间距差 30 mm（例如只放了一半）
  EXPECT_EQ(
    pipeline.verify_prediction(
      "t1", now, nvwa::facts::to_string(TowerState::STACK_READY), {0.350}, bad, 0.010,
      now - 0.5),
    TruthValue::FALSE);

  bool mismatch_seen = false;
  for (const nvwa::facts::VisionEvent & event : pipeline.snapshot(now).events) {
    if (event.code == nvwa::facts::EventCode::PREDICTION_MISMATCH) {
      mismatch_seen = true;
    }
  }
  EXPECT_TRUE(mismatch_seen);

  nvwa::perception::OperatorResult unknown;
  unknown.operator_name = "O_slot";
  unknown.truth = TruthValue::UNKNOWN;
  unknown.stamp_s = now;
  // 观测不可用 -> 必须返回 UNKNOWN（不能当失败，否则会诱导重放一层）。
  EXPECT_EQ(
    pipeline.verify_prediction(
      "t1", now, nvwa::facts::to_string(TowerState::COMPLETE), {}, unknown, 0.010,
      now - 0.5),
    TruthValue::UNKNOWN);
}

TEST(PipelineI5, VerifyPredictionRequiresExplicitPostObservation)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);

  EXPECT_EQ(
    pipeline.verify_prediction(
      "t1", now, nvwa::facts::to_string(TowerState::STACK_READY), {0.350}, std::nullopt,
      0.010, now - 0.5),
    TruthValue::UNKNOWN);

  bool missing_seen = false;
  for (const nvwa::facts::VisionEvent & event : pipeline.snapshot(now).events) {
    if (event.code == nvwa::facts::EventCode::POST_OBSERVATION_MISSING) {
      missing_seen = true;
    }
  }
  EXPECT_TRUE(missing_seen);
}

TEST(PipelineI5, VerifyPredictionRejectsObservationOlderThanAction)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);

  nvwa::perception::OperatorResult stale;
  stale.operator_name = "O_slot";
  stale.truth = TruthValue::TRUE;
  stale.quality =
    nvwa::facts::FitQuality::from_residual(0.0, 0.01, SourceLevel::L0_ROI_3D);
  stale.payload.state = TowerState::STACK_READY;
  stale.payload.delta_z_m = {0.350};
  stale.stamp_s = now - 1.0;  // 动作之前拍的

  EXPECT_EQ(
    pipeline.verify_prediction(
      "t1", now, nvwa::facts::to_string(TowerState::STACK_READY), {0.350}, stale, 0.010,
      now - 0.5),
    TruthValue::UNKNOWN);

  // 未标注观测时刻（0.0）的结果同样不得作为动作后证据。
  nvwa::perception::OperatorResult unstamped = stale;
  unstamped.stamp_s = 0.0;
  EXPECT_EQ(
    pipeline.verify_prediction(
      "t1", now, nvwa::facts::to_string(TowerState::STACK_READY), {0.350}, unstamped,
      0.010, now - 0.5),
    TruthValue::UNKNOWN);

  bool stale_seen = false;
  for (const nvwa::facts::VisionEvent & event : pipeline.snapshot(now).events) {
    if (event.code == nvwa::facts::EventCode::POST_OBSERVATION_STALE) {
      stale_seen = true;
    }
  }
  EXPECT_TRUE(stale_seen);
}

TEST(PipelineProtection, RequiresTwoOwnTowersWithOnePublic)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);

  bool satisfied = false;
  int own = 0;
  int public_count = 0;
  std::tie(satisfied, own, public_count) = pipeline.protected_towers(now);
  EXPECT_FALSE(satisfied);

  for (const char * slot_id : {"l1_private_1", "l1_public_1"}) {
    pipeline.observe_tower(
      slot_id, nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
      UpFace::PURE_RED);
  }
  std::tie(satisfied, own, public_count) = pipeline.protected_towers(now);
  EXPECT_TRUE(satisfied);
  EXPECT_EQ(own, 2);
  EXPECT_EQ(public_count, 1);
}

TEST(PipelineProtection, OpponentColouredTopDoesNotCount)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  for (const char * slot_id : {"l1_private_1", "l1_public_1"}) {
    pipeline.observe_tower(
      slot_id, nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
      UpFace::PURE_BLUE);
  }
  bool satisfied = false;
  int own = 0;
  int public_count = 0;
  std::tie(satisfied, own, public_count) = pipeline.protected_towers(now);
  EXPECT_FALSE(satisfied);
  EXPECT_EQ(own, 0);
}

TEST(PipelineProtection, ExpiredTowersDoNotCount)
{
  // P1/9.2：保护资格必须证明两座塔在**同一可信观察窗口**内成立，不能用过期塔凑数。
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  for (const char * slot_id : {"l1_private_1", "l1_public_1"}) {
    pipeline.observe_tower(
      slot_id, nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
      UpFace::PURE_RED);
  }
  bool satisfied = false;
  int own = 0;
  int public_count = 0;
  std::tie(satisfied, own, public_count) = pipeline.protected_towers(now);
  EXPECT_TRUE(satisfied);  // 观察时刻新鲜：成立

  // 超过 pose_max_age_s 后塔过期：不能继续拿它凑满两座。
  std::tie(satisfied, own, public_count) = pipeline.protected_towers(now + 1.0);
  EXPECT_FALSE(satisfied);
  EXPECT_EQ(own, 0);
}

TEST(PipelineProtection, QualificationLatchesAndPersistsAfterExpiry)
{
  // V3 3.6.2：资格一经合法达成，之后永久有效——当前观测断流不丢历史资格。
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  for (const char * slot_id : {"l1_private_1", "l1_public_1"}) {
    pipeline.observe_tower(
      slot_id, nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
      UpFace::PURE_RED);
  }
  pipeline.snapshot(now);  // 节拍：锁存当前可信证据
  EXPECT_TRUE(pipeline.protection_qualified());

  // 塔过期后 currently_confirmed 变 false，但历史资格仍在。
  bool satisfied = false;
  int own = 0;
  int public_count = 0;
  std::tie(satisfied, own, public_count) = pipeline.protected_towers(now + 1.0);
  EXPECT_FALSE(satisfied);
  EXPECT_TRUE(pipeline.protection_qualified());
  EXPECT_TRUE(pipeline.protection_proof().valid);
  EXPECT_EQ(pipeline.protection_proof().own_count, 2);
  EXPECT_EQ(pipeline.protection_proof().public_count, 1);
}

TEST(PipelineProtection, OpponentChangeDoesNotRevokeQualification)
{
  // 3.6.2 + 3.5.6/8.1.4：对方翻转导致当前归属变化，但不回退已获得的历史资格。
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  for (const char * slot_id : {"l1_private_1", "l1_public_1"}) {
    pipeline.observe_tower(
      slot_id, nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
      UpFace::PURE_RED);
  }
  pipeline.snapshot(now);
  EXPECT_TRUE(pipeline.protection_qualified());

  // 对方把 l1_private_1 顶面变成蓝色：当前 own 变 1，currently_confirmed=false。
  pipeline.observe_tower(
    "l1_private_1", nvwa::perception::test_support::stacked_tower_points(), 30.0, now + 0.01,
    UpFace::PURE_BLUE);
  pipeline.snapshot(now + 0.01);
  bool satisfied = false;
  int own = 0;
  int public_count = 0;
  std::tie(satisfied, own, public_count) = pipeline.protected_towers(now + 0.01);
  EXPECT_FALSE(satisfied);
  EXPECT_EQ(own, 1);
  EXPECT_TRUE(pipeline.protection_qualified());  // 历史资格不回退
}

TEST(PipelineProtection, ResetClearsQualification)
{
  // 比赛重新开始/重试：显式 reset 清历史资格，不靠掉帧触发。
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  for (const char * slot_id : {"l1_private_1", "l1_public_1"}) {
    pipeline.observe_tower(
      slot_id, nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
      UpFace::PURE_RED);
  }
  pipeline.snapshot(now);
  EXPECT_TRUE(pipeline.protection_qualified());
  pipeline.reset_protection();
  EXPECT_FALSE(pipeline.protection_qualified());
  EXPECT_FALSE(pipeline.protection_proof().valid);
}

TEST(PipelineTowerAge, FreshAlignmentDoesNotReviveExpiredStructure)
{
  // A3（任务书 9.1.3）：对齐事实变新，不能让早已过期的**结构**事实复活。
  // apply_tower_age_gate 用最旧的必要子事实（structure/top/alignment 取 min）判龄期，
  // 对齐刷新只动 alignment_observed_at_s，不顶整塔 stamp —— 结构过期就是过期。
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  pipeline.observe_tower(
    "l1_private_1", nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
    UpFace::PURE_RED);

  // 很晚之后才来一条"对齐合格"（结构时刻仍是 now=0，早已过期）。
  nvwa::facts::TowerAlignmentSnapshot snap;
  snap.tower_slot = "l1_private_1";
  snap.stamp_s = now + 100.0;
  snap.verified = true;
  ASSERT_TRUE(pipeline.update_tower_alignment(snap));

  const auto raw = pipeline.tower("l1_private_1");
  ASSERT_TRUE(raw.has_value());
  // 即使对齐是新鲜的，结构过期 → 龄期门控仍要降级。
  const nvwa::facts::TowerObservation gated =
    pipeline.apply_tower_age_gate(*raw, now + 101.0);
  EXPECT_EQ(gated.source_level, SourceLevel::L3_PRIOR);
  EXPECT_DOUBLE_EQ(gated.confidence, 0.0);
}

// ---------------------------------------------------------------------------
// 传递区事实：塔顶必须给出朝向与翻转方案（R2）
// ---------------------------------------------------------------------------
TEST(PipelineTransfer, TopPieceCarriesFlipPlan)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  PieceCandidate candidate;
  candidate.slot_id = "transfer_02";
  candidate.points = nvwa::perception::test_support::cube_visible_surfaces(
    Vec3{0.90, 0.28, edge / 2.0}, edge, {"+Z", "+X", "+Y"});
  candidate.color = TeamColor::RED;
  candidate.view_angle_deg = 30.0;
  candidate.top_pixels = 1500;
  candidate.stamp_s = now;
  candidate.image_bbox = std::array<int, 4>{{430, 300, 520, 390}};
  candidate.color_probe = nvwa::perception::test_support::face_probe();

  const auto observed = pipeline.observe_transfer({candidate}, now);
  ASSERT_EQ(observed.second.size(), 1U);
  ASSERT_EQ(observed.second[0].truth, TruthValue::TRUE) << observed.second[0].to_json();
  ASSERT_EQ(observed.first.size(), 1U);
  const nvwa::facts::PieceObservation & piece = observed.first[0];
  EXPECT_EQ(piece.kind, PieceKind::TOP_200);
  EXPECT_EQ(piece.up_face, UpFace::MIXED);  // 开赛状态是侧面向上（4.1.4）
  ASSERT_TRUE(piece.flip.has_value());
  EXPECT_TRUE(piece.flip->needed);
  EXPECT_EQ(piece.flip->target_color, TeamColor::RED);
}

TEST(PipelineTransfer, ObserveTopFaceRequiresStationary)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  pipeline.update_base_pose(nvwa::perception::test_support::base_pose(0.0, 0.0, 0.0), 0.0);
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  // R3.2：时间用 ObservationTime 传。处理时刻 0.10 用于静止门限，采集时刻另给。
  const nvwa::perception::OperatorResult result = pipeline.observe_top_face(
    "transfer_02",
    nvwa::perception::test_support::cube_visible_surfaces(Vec3{0.9, 0.3, edge / 2.0}, edge),
    30.0, nvwa::facts::make_observation_time(0.09, 0.095, 0.10, "wrist"),
    nvwa::perception::test_support::face_probe());
  EXPECT_EQ(result.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "NOT_STATIC");
}

TEST(PipelineSnapshot, DiagnosticsAreSelfExplaining)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  const nvwa::facts::PerceptionSnapshot snapshot = pipeline.snapshot(now);
  bool has_team = false;
  bool has_map_warning = false;
  for (const std::string & line : snapshot.diagnostics) {
    if (line == "team=RED") {
      has_team = true;
    }
    if (line == "map=coarse-navigation-only") {
      has_map_warning = true;
    }
  }
  EXPECT_TRUE(has_team);
  EXPECT_TRUE(has_map_warning);
  EXPECT_DOUBLE_EQ(snapshot.stamp_s, now);
}
}  // namespace

// ---------------------------------------------------------------------------
// S0：整塔层间对齐事实的生命周期
// ---------------------------------------------------------------------------
namespace
{
nvwa::facts::LayerPairAlignment make_good_pair(int lower)
{
  const double edge = nvwa::facts::rules::FOUNDATION.max_edge_m();
  const nvwa::facts::PieceKind kind = nvwa::facts::PieceKind::HEAVY_350;
  nvwa::facts::LayerAlignment alignment;
  alignment.valid = true;
  alignment.edge_alignment_valid = true;
  alignment.edge_alignment_valid = true;
  alignment.tower_slot = "l1_public_1";
  alignment.lower_id = "L" + std::to_string(lower);
  alignment.upper_id = "L" + std::to_string(lower + 1);
  alignment.support_overlap_ratio = 1.0;
  alignment.edge_match_count = 4;
  (void)edge;
  (void)kind;

  nvwa::facts::LayerPairAlignment pair;
  pair.lower_layer = lower;
  pair.upper_layer = lower + 1;
  pair.observable = true;
  pair.alignment = alignment;
  return pair;
}
}  // namespace

TEST(PipelineS0, SnapshotUpdatesTowerAlignment)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  pipeline.observe_tower(
    "l1_public_1", nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
    UpFace::PURE_RED);

  const auto pairs = std::vector<nvwa::facts::LayerPairAlignment>{
    make_good_pair(0), make_good_pair(1)};
  auto snapshot = nvwa::perception::aggregate_tower_alignment(pairs, 2, true, "l1_public_1", now);
  ASSERT_TRUE(snapshot.verified) << snapshot.reason;
  EXPECT_TRUE(pipeline.update_tower_alignment(snapshot));

  const auto tower = pipeline.tower("l1_public_1");
  ASSERT_TRUE(tower.has_value());
  EXPECT_TRUE(tower->alignment_verified);
  EXPECT_TRUE(tower->alignment_precise);
  EXPECT_EQ(tower->alignment_pair_count, 2);
  EXPECT_EQ(tower->alignment_pair_verified, 2);
  EXPECT_TRUE(tower->alignment_reason.empty()) << tower->alignment_reason;

  const auto stored = pipeline.tower_alignment("l1_public_1");
  ASSERT_TRUE(stored.has_value());
  EXPECT_TRUE(stored->verified);
}

TEST(PipelineS0, SnapshotDoesNotInventTower)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  auto snapshot = nvwa::perception::aggregate_tower_alignment(
    {make_good_pair(0), make_good_pair(1)}, 2, true, "no_such_tower", 1.0);
  EXPECT_FALSE(pipeline.update_tower_alignment(snapshot));
  EXPECT_FALSE(pipeline.tower("no_such_tower").has_value());
}

TEST(PipelineS0, InvalidationKeepsStructureButClearsAlignment)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  pipeline.observe_tower(
    "l1_public_1", nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
    UpFace::PURE_RED);
  auto snapshot = nvwa::perception::aggregate_tower_alignment(
    {make_good_pair(0), make_good_pair(1)}, 2, true, "l1_public_1", now);
  ASSERT_TRUE(pipeline.update_tower_alignment(snapshot));

  const bool structure_before =
    pipeline.tower("l1_public_1")->structurally_complete;
  ASSERT_TRUE(structure_before);

  pipeline.invalidate_tower_alignment("l1_public_1", "ALIGNMENT_STALE");

  const auto tower = pipeline.tower("l1_public_1");
  ASSERT_TRUE(tower.has_value());
  EXPECT_FALSE(tower->alignment_verified);
  EXPECT_FALSE(tower->alignment_precise);
  EXPECT_EQ(tower->alignment_pair_verified, 0);
  EXPECT_EQ(tower->alignment_reason, "ALIGNMENT_STALE");
  // 结构事实必须原样保留。
  EXPECT_EQ(tower->structurally_complete, structure_before);

  // 旧快照作废，但 generation 递增（便于区分"旧结论"与"没测过"）。
  const auto stored = pipeline.tower_alignment("l1_public_1");
  ASSERT_TRUE(stored.has_value());
  EXPECT_FALSE(stored->verified);
  EXPECT_EQ(stored->reason, "ALIGNMENT_STALE");
  EXPECT_GE(stored->generation, 1U);
}

TEST(PipelineS0, PreviousSuccessDoesNotSurviveMissingPairs)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  pipeline.observe_tower(
    "l1_public_1", nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
    UpFace::PURE_RED);
  auto good = nvwa::perception::aggregate_tower_alignment(
    {make_good_pair(0), make_good_pair(1)}, 2, true, "l1_public_1", now);
  ASSERT_TRUE(pipeline.update_tower_alignment(good));
  ASSERT_TRUE(pipeline.tower("l1_public_1")->alignment_verified);

  // 第二轮：一层都没测出来。
  pipeline.invalidate_tower_alignment("l1_public_1", "ALIGNMENT_STALE");
  auto empty = nvwa::perception::aggregate_tower_alignment({}, 2, true, "l1_public_1", now + 1.0);
  ASSERT_TRUE(pipeline.update_tower_alignment(empty));

  const auto tower = pipeline.tower("l1_public_1");
  EXPECT_FALSE(tower->alignment_verified);
  EXPECT_EQ(tower->alignment_reason, "LAYER_PAIR_MISSING");
}

TEST(PipelineS0, EdgeEvidenceMissingIsDistinguishable)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  pipeline.observe_tower(
    "l1_public_1", nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
    UpFace::PURE_RED);

  auto pair = make_good_pair(0);
  pair.alignment.edge_alignment_valid = false;  // 中心合格，棱线证据不足
  pair.alignment.edge_match_count = 1;
  const auto snapshot = nvwa::perception::aggregate_tower_alignment(
    {pair}, 1, true, "l1_public_1", now);
  ASSERT_FALSE(snapshot.verified);
  ASSERT_EQ(snapshot.reason, "EDGE_EVIDENCE_MISSING");
  EXPECT_TRUE(pipeline.update_tower_alignment(snapshot));

  const auto tower = pipeline.tower("l1_public_1");
  EXPECT_FALSE(tower->alignment_verified);
  EXPECT_EQ(tower->alignment_reason, "EDGE_EVIDENCE_MISSING");
}

TEST(PipelineS0, RelaxedEdgeRequirementAllowsCenterOnly)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  pipeline.observe_tower(
    "l1_public_1", nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
    UpFace::PURE_RED);
  auto pair = make_good_pair(0);
  pair.alignment.edge_alignment_valid = false;
  const auto snapshot = nvwa::perception::aggregate_tower_alignment(
    {pair}, 1, /*require_edges=*/false, "l1_public_1", now);
  ASSERT_TRUE(snapshot.verified) << snapshot.reason;
  EXPECT_TRUE(pipeline.update_tower_alignment(snapshot));
  EXPECT_TRUE(pipeline.tower("l1_public_1")->alignment_verified);
}

TEST(PipelineI2, TowerAgeGateDegradesStaleStructure)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();

  nvwa::facts::TowerObservation tower;
  tower.state = TowerState::COMPLETE;
  tower.confidence = 0.95;
  tower.source_level = SourceLevel::L0_ROI_3D;
  tower.stamp_s = 10.0;

  // 新鲜：原样返回，不降级。
  const auto fresh = pipeline.apply_tower_age_gate(tower, 10.0 + 0.05);
  EXPECT_DOUBLE_EQ(fresh.confidence, 0.95);
  EXPECT_EQ(fresh.source_level, SourceLevel::L0_ROI_3D);

  // 过期：置信度归零 + 降 L3，且**保留原始观测时刻**（不能刷新成 now）。
  const auto stale = pipeline.apply_tower_age_gate(tower, 10.0 + 5.0);
  EXPECT_DOUBLE_EQ(stale.confidence, 0.0);
  EXPECT_EQ(stale.source_level, SourceLevel::L3_PRIOR);
  EXPECT_DOUBLE_EQ(stale.stamp_s, 10.0);
}

TEST(PipelineI2, FreshAlignmentCannotReviveStaleTowerStructure)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();

  nvwa::facts::TowerObservation tower;
  tower.state = TowerState::COMPLETE;
  tower.confidence = 0.9;
  tower.source_level = SourceLevel::L0_ROI_3D;
  tower.stamp_s = 1.0;                   // 结构：1.0 s 那次扫描
  tower.structure_observed_at_s = 1.0;
  tower.alignment_observed_at_s = 2.0;   // 对齐：刚刚重测过

  // 2.02 s 消费：对齐新鲜，结构早已过期 -> 整塔必须仍被判为不可用。
  const auto gated = pipeline.apply_tower_age_gate(tower, 2.02);
  EXPECT_DOUBLE_EQ(gated.confidence, 0.0);
  EXPECT_EQ(gated.source_level, SourceLevel::L3_PRIOR);

  // 反向：结构也重测过（都新鲜）时不得被误降级，证明门控不是"一律降级"。
  nvwa::facts::TowerObservation both_fresh = tower;
  both_fresh.stamp_s = 2.0;
  both_fresh.structure_observed_at_s = 2.0;
  const auto ok = pipeline.apply_tower_age_gate(both_fresh, 2.02);
  EXPECT_DOUBLE_EQ(ok.confidence, 0.9);
  EXPECT_EQ(ok.source_level, SourceLevel::L0_ROI_3D);
}

TEST(TimeVerdict, FutureStampIsNotFresh)
{
  using nvwa::perception::classify_observation_time;
  using nvwa::perception::TimeVerdict;
  const double max_age = 0.10;

  // 20 ms 前观测：新鲜。
  EXPECT_EQ(classify_observation_time(99.98, 100.0, max_age), TimeVerdict::FRESH);
  // 500 ms 前：过期。
  EXPECT_EQ(classify_observation_time(99.5, 100.0, max_age), TimeVerdict::STALE);
  // 未来 1 s：时钟跳变/跨时钟域/回放 —— 不是新鲜，也不能算普通过期。
  EXPECT_EQ(classify_observation_time(101.0, 100.0, max_age), TimeVerdict::FUTURE_SKEW);
  // 容差内的负龄期（正常抖动）：仍算新鲜。
  EXPECT_EQ(classify_observation_time(100.2, 100.0, max_age), TimeVerdict::FRESH);
  // 刚好越过容差边界：判 FUTURE_SKEW。
  EXPECT_EQ(
    classify_observation_time(100.0 + 0.5 + 0.01, 100.0, max_age), TimeVerdict::FUTURE_SKEW);
  // 时刻/阈值不可用：MISSING，不猜。
  EXPECT_EQ(
    classify_observation_time(std::nan(""), 100.0, max_age), TimeVerdict::MISSING);
  EXPECT_EQ(classify_observation_time(99.9, 100.0, 0.0), TimeVerdict::MISSING);
}

TEST(PipelineI2, FutureTowerStampIsDegraded)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();

  nvwa::facts::TowerObservation tower;
  tower.state = TowerState::COMPLETE;
  tower.confidence = 0.9;
  tower.source_level = SourceLevel::L0_ROI_3D;
  tower.stamp_s = 101.0;                  // 比 now 还晚 1 s
  tower.structure_observed_at_s = 101.0;

  const auto gated = pipeline.apply_tower_age_gate(tower, 100.0);
  EXPECT_DOUBLE_EQ(gated.confidence, 0.0);
  EXPECT_EQ(gated.source_level, SourceLevel::L3_PRIOR);
}

static_assert(
  nvwa::perception::kObservationFutureToleranceS ==
    nvwa::facts::kObservationFutureToleranceS,
  "感知层未来容差必须来自 nvwa_facts 的单一来源");

// ---------------------------------------------------------------------------
// R3.2：观测时间契约
//
// 真实缺陷：observe_top() 曾经把**处理时刻** now_s() 当观测时刻写进事实。
// 事实于是永远显示"刚刚采集"，处理延迟被掩盖，也无法与 TF / 动作后观测对齐。
// ---------------------------------------------------------------------------

TEST(PipelineTimeContract, MissingObservedTimeIsUnknownNotNowTime)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  nvwa::facts::ObservationTime time;  // observed_at_s 保持 NaN
  time.processed_at_s = 1.0;
  const nvwa::perception::OperatorResult result = pipeline.observe_top_face(
    "transfer_02",
    nvwa::perception::test_support::cube_visible_surfaces(Vec3{0.9, 0.3, edge / 2.0}, edge),
    30.0, time, nvwa::perception::test_support::face_probe());
  EXPECT_EQ(result.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "OBSERVED_TIME_INVALID");
}

TEST(PipelineTimeContract, FactStampCarriesObservedTimeNotProcessedTime)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  nvwa::perception::test_support::make_stationary(pipeline);
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  const double observed = 0.92;
  const double processed = 1.00;  // 处理晚了 80 ms
  const nvwa::facts::ObservationTime time = nvwa::facts::make_observation_time(
    observed, 0.925, processed, "wrist");
  const nvwa::perception::OperatorResult result = pipeline.observe_top_face(
    "transfer_02",
    nvwa::perception::test_support::cube_visible_surfaces(Vec3{0.9, 0.3, edge / 2.0}, edge),
    30.0, time, nvwa::perception::test_support::face_probe());
  ASSERT_TRUE(result.ok()) << (result.reason.has_value() ? result.reason->code : "无原因");
  EXPECT_DOUBLE_EQ(result.stamp_s, observed) << "事实时刻必须是采集时刻";
  EXPECT_NE(result.stamp_s, processed) << "不许把处理时刻写进事实";
}

TEST(PipelineTimeContract, HoleWithoutObservedTimeIsRejected)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  nvwa::facts::ObservationTime time;
  time.processed_at_s = 2.0;
  const nvwa::perception::OperatorResult result = pipeline.observe_hole(
    "pedestal_A", {}, std::nullopt, time);
  EXPECT_EQ(result.truth, TruthValue::UNKNOWN);
  ASSERT_TRUE(result.reason.has_value());
  EXPECT_EQ(result.reason->code, "OBSERVED_TIME_INVALID");
}

TEST(PipelineStonePlacement, BallGradingStates)
{
  // V3 3.6.5/3.6.9：五色石落座分级 BALL_SEEN / BALL_OVER_SOCKET / BALL_STABLE_SEATED。
  // RELEASE_CONFIRMED（夹爪已松开）视觉无法观测，恒 UNKNOWN，不在视觉层造假。
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  nvwa::perception::test_support::make_stationary(pipeline);
  const double observed = 100.0;
  const nvwa::facts::ObservationTime time =
    nvwa::facts::make_observation_time(observed, observed, observed, "wrist");

  const double ball_radius = nvwa::facts::rules::STONE_DIAMETER_M / 2.0;
  const double hole_radius = nvwa::facts::rules::FIELD.central_base_hole_radius_m();
  const Vec3 socket{3.60, 0.00, 1.70};  // central_base 座面（静止在原点，base_link==map）

  // 座孔（新鲜参考，stamp 落在 last_results_，用 last_result 取到带 stamp 的版本）
  pipeline.observe_hole(
    "central_base", nvwa::perception::test_support::circle_points(socket, hole_radius), 10.0, time);
  const auto hole_opt = pipeline.last_result("pedestal:central_base");
  ASSERT_TRUE(hole_opt.has_value());
  const nvwa::perception::OperatorResult hole = *hole_opt;

  // 球在座孔正上方 → BALL_STABLE_SEATED
  const Vec3 seated_center{socket.x, socket.y, socket.z + ball_radius};
  const nvwa::perception::OperatorResult seated = pipeline.observe_ball_placed(
    "central_base",
    nvwa::perception::test_support::sphere_points(seated_center, ball_radius), time, hole);
  ASSERT_TRUE(seated.ok());
  EXPECT_EQ(seated.payload.stone_state, "BALL_STABLE_SEATED");

  // 球偏离座孔 → BALL_OVER_SOCKET
  const Vec3 offset_center{socket.x + 0.10, socket.y, socket.z + ball_radius};
  const nvwa::perception::OperatorResult over = pipeline.observe_ball_placed(
    "central_base",
    nvwa::perception::test_support::sphere_points(offset_center, ball_radius), time, hole);
  ASSERT_TRUE(over.ok());
  EXPECT_EQ(over.payload.stone_state, "BALL_OVER_SOCKET");

  // 无座孔参考 → BALL_SEEN
  const nvwa::perception::OperatorResult seen = pipeline.observe_ball_placed(
    "central_base",
    nvwa::perception::test_support::sphere_points(seated_center, ball_radius), time, std::nullopt);
  ASSERT_TRUE(seen.ok());
  EXPECT_EQ(seen.payload.stone_state, "BALL_SEEN");
}

// 部署契约的默认值必须与任务书一致：这两条是 I1/I2 的时间基准，
// 被悄悄改成 0 会让"静止判定"和"龄期门控"静默失效（一切都通过，或一切都过期）。
TEST(PipelineConfig, DefaultsMatchDeploymentContract)
{
  const nvwa::facts::config::VisionConfig config =
    nvwa::perception::test_support::make_config();
  EXPECT_DOUBLE_EQ(config.static_before_measurement_s, 0.30);
  EXPECT_DOUBLE_EQ(config.pose_max_age_s, 0.10);
  EXPECT_EQ(config.tracking.frame_rate, 15);
  EXPECT_LE(config.tracking.max_blend_lag_s, config.pose_max_age_s + 1e-9);
}
