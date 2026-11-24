// 消息 -> 纯结构体的翻译。
//
// 这一层不依赖 rclcpp，所以"字段搬错、枚举映射错、时间戳取错"可以用普通
// gtest 覆盖：直接构造消息对象即可，不需要起节点、不需要中间件、不需要等待。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <utility>

#include "nvwa_br_mission_runner/convert.hpp"

namespace nmr = nvwa::mission;

namespace
{
void set_stamp(std_msgs::msg::Header & header, std::int32_t sec, std::uint32_t nanosec)
{
  header.stamp.sec = sec;
  header.stamp.nanosec = nanosec;
}
}  // namespace

// ---------------------------------------------------------------------------
// 时间戳
// ---------------------------------------------------------------------------
TEST(StampConvertTest, ZeroStampStaysZero)
{
  // (0, 0) 是 ROS 里"时间未设置"的惯用值。**原样返回 0**，不兜底成"现在"：
  // 兜底会让"驱动没填 stamp"彻底不可见，于是所有 TTL 判断都在用一个
  // 恰好等于收到时刻的假观测时刻，而它们看起来完全正常。
  EXPECT_DOUBLE_EQ(nmr::stamp_to_seconds(0, 0U), 0.0);
}

TEST(StampConvertTest, NormalStampConverts)
{
  EXPECT_DOUBLE_EQ(nmr::stamp_to_seconds(1234, 0U), 1234.0);
  EXPECT_DOUBLE_EQ(nmr::stamp_to_seconds(1, 500000000U), 1.5);
  EXPECT_NEAR(nmr::stamp_to_seconds(0, 1000000U), 0.001, 1e-12);
}

TEST(StampConvertTest, StampFromHeaderCarriesReceivedTime)
{
  const auto s = nmr::stamp_from_header(10, 0U, 99.5);
  EXPECT_DOUBLE_EQ(s.observed_at_s, 10.0);
  EXPECT_DOUBLE_EQ(s.received_s, 99.5);
  // 推导标记在 convert 层保持 false：推导只在 Blackboard::ingest_* 里做一次。
  EXPECT_FALSE(s.observed_is_derived);
}

// ---------------------------------------------------------------------------
// 枚举与数值
// ---------------------------------------------------------------------------
TEST(ConvertEnumTest, SourceLevelCodes)
{
  EXPECT_EQ(nmr::source_level_from_code(0), nmr::SourceLevel::L0_ROI_3D);
  EXPECT_EQ(nmr::source_level_from_code(1), nmr::SourceLevel::L1_2D_DEPTH);
  EXPECT_EQ(nmr::source_level_from_code(2), nmr::SourceLevel::L2_SINGLE_3D);
  EXPECT_EQ(nmr::source_level_from_code(3), nmr::SourceLevel::L3_PRIOR);
  // 越界编码取**最保守**一级：猜成 L0 会让来源不明的数据被允许用于精放。
  EXPECT_EQ(nmr::source_level_from_code(9), nmr::SourceLevel::L3_PRIOR);
}

TEST(ConvertEnumTest, ConfidenceIsClampedAndNaNIsZero)
{
  EXPECT_FLOAT_EQ(nmr::clamp_confidence(0.7F), 0.7F);
  EXPECT_FLOAT_EQ(nmr::clamp_confidence(1.5F), 1.0F);
  EXPECT_FLOAT_EQ(nmr::clamp_confidence(-0.2F), 0.0F);
  // NaN 归 0（不置信），不是归 1：归 1 会让"置信度算崩了"表现成"非常确信"，
  // 那是最坏的一种失败。
  EXPECT_FLOAT_EQ(nmr::clamp_confidence(std::nan("")), 0.0F);
  EXPECT_FLOAT_EQ(nmr::clamp_confidence(std::numeric_limits<float>::infinity()), 0.0F);
}

// ---------------------------------------------------------------------------
// SlotRecord
// ---------------------------------------------------------------------------
TEST(ConvertSlotTest, FieldsAreMovedVerbatim)
{
  nvwa_interfaces::msg::SlotRecord message;
  set_stamp(message.header, 100, 0U);
  message.header.frame_id = "base_link";
  message.group = "tower";
  message.slot_id = "l1_public_1";
  message.state = "COMPLETE";
  message.detail = "h=0.900m";
  message.confidence = 0.85F;
  message.source_level = 0;
  message.ttl_s = 10.0;

  const auto fact = nmr::to_slot_fact(message, 200.0);
  EXPECT_EQ(fact.slot_id, "l1_public_1");
  EXPECT_EQ(fact.group, "tower");
  EXPECT_EQ(fact.state, "COMPLETE");
  EXPECT_EQ(fact.detail, "h=0.900m");
  EXPECT_EQ(fact.frame_id, "base_link");
  EXPECT_FLOAT_EQ(fact.confidence, 0.85F);
  EXPECT_EQ(fact.source_level, nmr::SourceLevel::L0_ROI_3D);
  EXPECT_DOUBLE_EQ(fact.ttl_s, 10.0);
  EXPECT_DOUBLE_EQ(fact.stamp.observed_at_s, 100.0);
  EXPECT_DOUBLE_EQ(fact.stamp.received_s, 200.0);
}

TEST(ConvertSlotTest, ObservedAtTakesPrecedenceOverHeaderStamp)
{
  nvwa_interfaces::msg::SlotRecord message;
  set_stamp(message.header, 100, 0U);
  // `observed_at_s` 是**观测时刻**（不是写入时刻），比 header.stamp 更准。
  message.observed_at_s = 95.5;

  const auto fact = nmr::to_slot_fact(message, 200.0);
  EXPECT_DOUBLE_EQ(fact.stamp.observed_at_s, 95.5);
}

TEST(ConvertSlotTest, ZeroObservedAtFallsBackToHeader)
{
  nvwa_interfaces::msg::SlotRecord message;
  set_stamp(message.header, 100, 0U);
  message.observed_at_s = 0.0;

  const auto fact = nmr::to_slot_fact(message, 200.0);
  // 0 表示"没填"，退回 header.stamp（而不是留在 0 让事实看起来永久过期）。
  EXPECT_DOUBLE_EQ(fact.stamp.observed_at_s, 100.0);
}

TEST(ConvertSlotTest, NaNObservedAtFallsBackToHeader)
{
  nvwa_interfaces::msg::SlotRecord message;
  set_stamp(message.header, 100, 0U);
  message.observed_at_s = std::nan("");

  const auto fact = nmr::to_slot_fact(message, 200.0);
  // NaN 不能直接进比较（NaN 与任何数比较都是 false，会让过期判断失效）。
  EXPECT_DOUBLE_EQ(fact.stamp.observed_at_s, 100.0);
}

TEST(ConvertSlotTest, NegativeTtlBecomesZero)
{
  nvwa_interfaces::msg::SlotRecord message;
  set_stamp(message.header, 100, 0U);
  message.ttl_s = -5.0;

  const auto fact = nmr::to_slot_fact(message, 200.0);
  // 负 TTL 是配置错误。变成 0 表示"消息没给 TTL"，于是只受任务层 max_age_s 约束。
  EXPECT_DOUBLE_EQ(fact.ttl_s, 0.0);
}

TEST(ConvertSlotTest, ArrayConvertsAllItems)
{
  nvwa_interfaces::msg::SlotRecordArray message;
  set_stamp(message.header, 100, 0U);
  for (const auto * id : {"a", "b", "c"}) {
    nvwa_interfaces::msg::SlotRecord item;
    set_stamp(item.header, 100, 0U);
    item.slot_id = id;
    item.state = "EMPTY";
    item.confidence = 0.9F;
    message.items.push_back(item);
  }

  const auto facts = nmr::to_slot_facts(message, 200.0);
  ASSERT_EQ(facts.size(), 3u);
  EXPECT_EQ(facts[0].slot_id, "a");
  EXPECT_EQ(facts[2].slot_id, "c");
}

// ---------------------------------------------------------------------------
// Tower
// ---------------------------------------------------------------------------
TEST(ConvertTowerTest, StateCodesMapToNames)
{
  const std::pair<std::uint8_t, const char *> cases[] = {
    {0, "UNKNOWN"},     {1, "EMPTY"}, {2, "FOUNDATION_PLACED"}, {3, "STACK_READY"},
    {4, "COMPLETE"},    {5, "WRONG_ORDER"}, {6, "OCCUPIED_OR_INVALID"}, {7, "LEANING"},
  };
  for (const auto & [code, name] : cases) {
    nvwa_interfaces::msg::Tower message;
    set_stamp(message.header, 100, 0U);
    message.state = code;
    const auto fact = nmr::to_tower_fact(message, 200.0);
    EXPECT_EQ(fact.state_name, name) << "code=" << static_cast<int>(code);
  }
}

TEST(ConvertTowerTest, UnknownStateCodeGetsEmptyName)
{
  nvwa_interfaces::msg::Tower message;
  set_stamp(message.header, 100, 0U);
  message.state = 42;

  const auto fact = nmr::to_tower_fact(message, 200.0);
  EXPECT_EQ(fact.state_code, 42);
  // 名字留空，让任何按名字匹配的逻辑自然落到"不匹配"，
  // 而不是误匹配到某个已知状态。
  EXPECT_TRUE(fact.state_name.empty());
}

TEST(ConvertTowerTest, S0FieldsAreCarriedVerbatim)
{
  nvwa_interfaces::msg::Tower message;
  set_stamp(message.header, 100, 0U);
  message.header.frame_id = "base_link";
  message.slot_id = "l1_public_1";
  message.level = "L1";
  message.is_public_build_zone = true;
  message.structurally_complete = true;
  message.alignment_verified = true;
  message.alignment_precise = false;  // 粗判
  message.alignment_requires_edges = true;
  message.alignment_pair_count = 2;
  message.alignment_pair_verified = 1;
  message.alignment_reason = "EDGE_EVIDENCE_MISSING";
  message.layers = {"BOX", "BOX", "TOP"};
  message.foundation_team = 1;
  message.middle_team = 2;
  message.top_face_team = 0;
  message.confidence = 0.8F;

  const auto fact = nmr::to_tower_fact(message, 200.0);
  // 三个标记必须原样带过去，不能合并。
  EXPECT_TRUE(fact.structurally_complete);
  EXPECT_TRUE(fact.alignment_verified);
  EXPECT_FALSE(fact.alignment_precise);
  EXPECT_TRUE(fact.alignment_requires_edges);
  EXPECT_EQ(fact.alignment_pair_count, 2);
  EXPECT_EQ(fact.alignment_pair_verified, 1);
  EXPECT_EQ(fact.alignment_reason, "EDGE_EVIDENCE_MISSING");
  EXPECT_EQ(fact.foundation_team_code, 1);
  EXPECT_EQ(fact.middle_team_code, 2);
  EXPECT_EQ(fact.top_face_team_code, 0);
  EXPECT_EQ(fact.layer_count(), 3);
}

TEST(ConvertTowerTest, EmptyLayersMeansZeroLayers)
{
  nvwa_interfaces::msg::Tower message;
  set_stamp(message.header, 100, 0U);
  const auto fact = nmr::to_tower_fact(message, 200.0);
  EXPECT_EQ(fact.layer_count(), 0);
}

// ---------------------------------------------------------------------------
// LayerAlignment
// ---------------------------------------------------------------------------
TEST(ConvertAlignmentTest, FieldsAreMovedVerbatim)
{
  nvwa_interfaces::msg::LayerAlignment message;
  set_stamp(message.header, 100, 0U);
  message.header.frame_id = "base_link";
  message.tower_slot = "l1_public_1";
  message.lower_id = "track_1";
  message.upper_id = "track_2";
  message.dx_m = 0.012;
  message.dy_m = -0.004;
  message.delta_yaw_rad = 0.05;
  message.tilt_deg = 1.2;
  message.support_overlap_ratio = 0.95;
  message.max_extent_m = 0.18;
  message.valid = true;
  message.confidence = 0.77F;
  message.reason.clear();
  message.edge_match_count = 4;
  message.edge_max_error_m = 0.003;
  message.edge_angle_error_deg = 0.4;
  message.edge_alignment_valid = true;
  message.edge_evidence_conflict = false;
  message.correction_x_m = -0.012;
  message.correction_y_m = 0.004;
  message.center_uncertainty_m = 0.002;

  const auto fact = nmr::to_alignment_fact(message, 200.0);
  EXPECT_EQ(fact.tower_slot, "l1_public_1");
  EXPECT_EQ(fact.frame_id, "base_link");
  EXPECT_DOUBLE_EQ(fact.dx_m, 0.012);
  EXPECT_DOUBLE_EQ(fact.dy_m, -0.004);
  EXPECT_DOUBLE_EQ(fact.max_extent_m, 0.18);
  EXPECT_TRUE(fact.valid);
  EXPECT_TRUE(fact.edge_alignment_valid);
  EXPECT_EQ(fact.edge_match_count, 4);
  EXPECT_DOUBLE_EQ(fact.correction_x_m, -0.012);
  EXPECT_DOUBLE_EQ(fact.center_uncertainty_m, 0.002);
}

TEST(ConvertAlignmentTest, NaNSigmaStaysNaN)
{
  nvwa_interfaces::msg::LayerAlignment message;
  set_stamp(message.header, 100, 0U);
  message.center_uncertainty_m = std::nan("");

  const auto fact = nmr::to_alignment_fact(message, 200.0);
  // NaN 是**有意义的**（视觉侧约定：不可估计用 NaN，不用 0）。
  // 换成 0 等于宣布"不确定度为零"，那是最危险的一种谎报。
  EXPECT_TRUE(std::isnan(fact.center_uncertainty_m));
}

TEST(ConvertAlignmentTest, DefaultSourceLevelIsConservative)
{
  nvwa_interfaces::msg::LayerAlignment message;
  set_stamp(message.header, 100, 0U);
  const auto fact = nmr::to_alignment_fact(message, 200.0);
  // 对齐事实消息没有 source_level 字段。按"粗判"对待而不是最可信等级。
  EXPECT_EQ(fact.source_level, nmr::SourceLevel::L1_2D_DEPTH);
}

TEST(ConvertAlignmentLevel, GradesByEvidence)
{
  using nvwa::facts::SourceLevel;
  const double finite = 0.004;
  const double nan = std::numeric_limits<double>::quiet_NaN();

  // 完整证据（成立 + 有棱线配对 + 无冲突 + 不确定度可量化）-> L0
  EXPECT_EQ(
    nvwa::mission::alignment_source_level(true, true, false, finite),
    SourceLevel::L0_ROI_3D);
  // 棱线证据缺席（只有中心点）-> L1
  EXPECT_EQ(
    nvwa::mission::alignment_source_level(true, false, false, finite),
    SourceLevel::L1_2D_DEPTH);
  // 证据冲突 -> L1，不挑一个信
  EXPECT_EQ(
    nvwa::mission::alignment_source_level(true, true, true, finite),
    SourceLevel::L1_2D_DEPTH);
  // 不确定度不可量化 -> L1（NaN 不得当 0）
  EXPECT_EQ(
    nvwa::mission::alignment_source_level(true, true, false, nan),
    SourceLevel::L1_2D_DEPTH);
  // 测量不成立 -> L1（不压成 L3："用先验顶替"与"测量失败"是两件事），
  // 结论层面由 alignment_truth 返回 UNKNOWN。
  EXPECT_EQ(
    nvwa::mission::alignment_source_level(false, true, false, finite),
    SourceLevel::L1_2D_DEPTH);
}
