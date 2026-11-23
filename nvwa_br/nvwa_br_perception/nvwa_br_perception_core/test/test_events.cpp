// 事件测试：边沿触发、去抖、以及"事件里不能出现意图"。
//
// 为什么这些值得单独测
// -------------------
// 5 Hz 的话题上，如果事件是**电平触发**（每帧都发），行为树会看到 LAYER_OK 反复出现，
// 误以为"层数在跳变"，于是重复触发动作 —— 赛场上表现为"搭好一层又去抓一件"。
// 这类 bug 不会让任何几何测试失败，只会在联调时空转，所以必须专门守住。
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "nvwa_facts/rules.hpp"
#include "nvwa_br_perception_core/events.hpp"
#include "nvwa_br_perception_core/pipeline.hpp"
#include "nvwa_br_perception_core/transfer.hpp"
#include "test_support.hpp"

namespace
{
using nvwa::facts::EventCode;
using nvwa::facts::SlotGroup;
using nvwa::facts::SourceLevel;
using nvwa::facts::TeamColor;
using nvwa::facts::UpFace;
using nvwa::perception::PieceCandidate;
using nvwa::perception::VisionPipeline;

bool has_code(const std::vector<nvwa::facts::VisionEvent> & events, EventCode code)
{
  for (const nvwa::facts::VisionEvent & event : events) {
    if (event.code == code) {
      return true;
    }
  }
  return false;
}

int count_code(const std::vector<nvwa::facts::VisionEvent> & events, EventCode code)
{
  int count = 0;
  for (const nvwa::facts::VisionEvent & event : events) {
    if (event.code == code) {
      ++count;
    }
  }
  return count;
}

// ---------------------------------------------------------------------------
// 边沿触发：同一状态重复观测 -> 只发一次
// ---------------------------------------------------------------------------
TEST(EdgeTrigger, TowerOkEmittedOnce)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  pipeline.observe_tower(
    "l1_public_1", nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
    UpFace::PURE_RED);

  EXPECT_TRUE(has_code(pipeline.snapshot(now).events, EventCode::TOWER_OK));
  EXPECT_FALSE(has_code(pipeline.snapshot(now + 0.2).events, EventCode::TOWER_OK));
}

TEST(EdgeTrigger, StateChangeEmitsNewEvent)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  pipeline.observe_tower(
    "l1_public_1", nvwa::perception::test_support::stacked_tower_points(), 30.0, now,
    UpFace::PURE_RED);
  pipeline.snapshot(now);

  // 换成"只有塔基" -> 应发 LAYER_OK（层数减少也是一种状态变化）。
  pipeline.observe_tower(
    "l1_public_1", nvwa::perception::test_support::stacked_tower_points(1.2, 0.3, std::nullopt, 1),
    30.0, now + 0.3);
  EXPECT_TRUE(has_code(pipeline.snapshot(now + 0.3).events, EventCode::LAYER_OK));
}

TEST(EdgeTrigger, WrongOrderRaisesAlarm)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  const double base_z = nvwa::facts::rules::FIELD.l1_build_floor_z_m();
  std::vector<nvwa::facts::Vec3> points;
  const std::array<double, 3> edges{{0.350, 0.200, 0.350}};
  const std::array<double, 3> bottoms{{0.0, 0.350, 0.550}};
  for (std::size_t index = 0; index < edges.size(); ++index) {
    const std::vector<nvwa::facts::Vec3> cube = nvwa::perception::test_support::cube_points(
      nvwa::facts::Vec3{1.2, 0.3, base_z + bottoms[index] + edges[index] / 2.0},
      edges[index]);
    points.insert(points.end(), cube.begin(), cube.end());
  }
  pipeline.observe_tower("l1_public_1", points, 30.0, now);
  // 注意：FALSE 的塔不进 fact 集合，因此事件来自"落表状态"这条路径 —— 这里直接验证
  // 世界状态表里写的是 WRONG_ORDER（行为树的异常分支依据），并验证不出 TOWER_OK。
  const nvwa::facts::SlotRecord record =
    pipeline.world().get(SlotGroup::TOWER, "l1_public_1", now);
  EXPECT_EQ(record.state, nvwa::facts::to_string(nvwa::facts::TowerState::WRONG_ORDER));
  EXPECT_FALSE(has_code(pipeline.snapshot(now).events, EventCode::TOWER_OK));
}

// ---------------------------------------------------------------------------
// 传递区事件：R2 的"需要翻转"与 R1 的"这里没货"
// ---------------------------------------------------------------------------
TEST(TransferEvent, TopNeedsFlipEmittedOncePerPiece)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = nvwa::perception::test_support::make_stationary(pipeline);
  const double edge = nvwa::facts::rules::TOP.max_edge_m();
  PieceCandidate candidate;
  candidate.slot_id = "transfer_02";
  candidate.points = nvwa::perception::test_support::cube_visible_surfaces(
    nvwa::facts::Vec3{0.9, 0.28, edge / 2.0}, edge, {"+Z", "+X", "+Y"});
  candidate.color = TeamColor::RED;
  candidate.view_angle_deg = 30.0;
  candidate.top_pixels = 1500;
  candidate.stamp_s = now;
  candidate.image_bbox = std::array<int, 4>{{430, 300, 520, 390}};
  candidate.color_probe = nvwa::perception::test_support::face_probe();

  pipeline.observe_transfer({candidate}, now);
  EXPECT_TRUE(has_code(pipeline.snapshot(now).events, EventCode::TOP_NEEDS_FLIP));

  // 同一件再报一次 -> 不发（边沿）。
  pipeline.observe_transfer({candidate}, now + 0.2);
  EXPECT_FALSE(has_code(pipeline.snapshot(now + 0.2).events, EventCode::TOP_NEEDS_FLIP));
}

TEST(TransferEvent, NoPieceOnlyWhenAllKnownEmpty)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double now = 1.0;
  // 只把一个槽位标成 EMPTY，其余仍是 UNKNOWN -> 不得断言"传递区空"。
  pipeline.observe_empty(SlotGroup::TRANSFER, "transfer_01", now, 0.9);
  EXPECT_FALSE(has_code(pipeline.snapshot(now).events, EventCode::NO_PIECE_IN_TRANSFER));

  // 全部 6 个槽位都确认空 -> 这时才能发。
  for (const std::string & slot_id : pipeline.config().world_slots.at("transfer")) {
    pipeline.observe_empty(SlotGroup::TRANSFER, slot_id, now + 0.1, 0.9);
  }
  EXPECT_TRUE(has_code(pipeline.snapshot(now + 0.1).events, EventCode::NO_PIECE_IN_TRANSFER));
  // 边沿：同一状态再取一帧不重复发。
  EXPECT_FALSE(has_code(pipeline.snapshot(now + 0.2).events, EventCode::NO_PIECE_IN_TRANSFER));
}

TEST(TransferEvent, NoTopAvailableRequiresObservation)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const std::vector<nvwa::facts::VisionEvent> events = pipeline.snapshot(0.0).events;
  EXPECT_FALSE(has_code(events, EventCode::NO_TOP_AVAILABLE));
}

// ---------------------------------------------------------------------------
// 去抖：低置信度事件不能每帧刷屏
// ---------------------------------------------------------------------------
TEST(EventDebounce, LowConfidenceRepeatIntervalIsRespected)
{
  VisionPipeline pipeline = nvwa::perception::test_support::make_pipeline();
  const double repeat = pipeline.config().events.low_confidence_repeat_s;
  EXPECT_LT(repeat, 10.0);

  for (const double offset : {0.0, 0.1}) {
    nvwa::facts::SlotRecord record;
    record.group = nvwa::facts::to_string(SlotGroup::TRANSFER);
    record.slot_id = "transfer_01";
    record.state = "350_RED";
    record.confidence = 0.1;
    record.stamp_s = 1.0 + offset;
    record.source_level = SourceLevel::L0_ROI_3D;
    record.ttl_s = 5.0;
    record.detail = "low";
    pipeline.mutable_world().update(record);

    const std::vector<nvwa::facts::VisionEvent> events = pipeline.snapshot(1.0 + offset).events;
    if (offset > 0.0) {
      // 两次间隔 0.1 s < repeat -> 第二次不应再发。
      EXPECT_EQ(count_code(events, EventCode::LOW_CONFIDENCE), 0);
    }
  }

  // 超过 repeat 之后才允许再发一次（否则"一直看不清"就永远不报警了）。
  nvwa::facts::SlotRecord record;
  record.group = nvwa::facts::to_string(SlotGroup::TRANSFER);
  record.slot_id = "transfer_01";
  record.state = "350_RED";
  record.confidence = 0.1;
  record.stamp_s = 1.0 + repeat + 0.5;
  record.source_level = SourceLevel::L0_ROI_3D;
  record.ttl_s = 5.0;
  record.detail = "low";
  pipeline.mutable_world().update(record);
  EXPECT_EQ(count_code(pipeline.snapshot(1.0 + repeat + 0.6).events, EventCode::LOW_CONFIDENCE), 1);
}

// ---------------------------------------------------------------------------
// 事件码里不允许出现动作意图（视觉只发事实）
// ---------------------------------------------------------------------------
TEST(EventVocabulary, NoIntentWords)
{
  const std::vector<std::string> forbidden{"PICK", "PLACE", "MOVE", "START", "GO_", "GRAB",
                                           "RELEASE"};
  const std::array<EventCode, 12> codes{
    EventCode::LAYER_OK, EventCode::TOWER_OK, EventCode::TOWER_WRONG_ORDER,
    EventCode::TOWER_LEANING, EventCode::SLOT_OCCUPIED, EventCode::TOP_NEEDS_FLIP,
    EventCode::TOP_FACE_MISMATCH, EventCode::NO_TOP_AVAILABLE, EventCode::NO_PIECE_IN_TRANSFER,
    EventCode::LOW_CONFIDENCE, EventCode::PREDICTION_MISMATCH, EventCode::STONE_SEATED};
  for (const EventCode code : codes) {
    const std::string text = nvwa::facts::to_string(code);
    for (const std::string & word : forbidden) {
      EXPECT_EQ(text.find(word), std::string::npos) << text << " 含意图词 " << word;
    }
  }
}

TEST(EventDeriver, StoneSeatedOnlyOnEdge)
{
  nvwa::perception::EventDeriver deriver;
  nvwa::facts::WorldStateTable world;
  world.register_slots(SlotGroup::PEDESTAL, {"central_base"}, 10.0);

  nvwa::facts::SlotRecord record;
  record.group = "pedestal";
  record.slot_id = "central_base";
  record.state = "PRESENT";
  record.confidence = 0.9;
  record.stamp_s = 1.0;
  record.source_level = SourceLevel::L0_ROI_3D;
  record.ttl_s = 10.0;
  world.update(record);
  EXPECT_FALSE(has_code(deriver.derive(1.0, {}, {}, TeamColor::RED, world), EventCode::STONE_SEATED));

  record.state = "PRESENT_STONE";
  record.stamp_s = 1.5;
  world.update(record);
  EXPECT_TRUE(has_code(deriver.derive(1.5, {}, {}, TeamColor::RED, world), EventCode::STONE_SEATED));
  // 边沿：同一状态再取一帧不重复发。
  EXPECT_FALSE(
    has_code(deriver.derive(1.6, {}, {}, TeamColor::RED, world), EventCode::STONE_SEATED));
}
}  // namespace
