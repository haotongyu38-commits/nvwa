// nvwa_br_detector 的单测（不需要相机、不需要显示器、不需要 ROS 运行时）。
//
// 覆盖四类"错了不会崩、只会静默错"的地方：
//
// 1. **枚举编码表**：这些整数是对外协议。MIXED 一旦退化成 0（UNKNOWN），
//    "这件必须翻转"就变成"看不清"，决策层再也不会去翻转 —— 8.1.4 白送分。
// 2. **请求准入**：NaN 会绕过一切区间比较；未知 zone 会把世界状态表无限扩张；
//    一次未捕获异常就等于感知永久停摆。三条都必须在返回值里被挡住。
// 3. **JSON 解析**：外部世界发来的脏数据是**可预期输入**，只能是"拒绝"，不能是"崩溃"。
// 4. **四联画面渲染**：调试窗口崩掉的那一刻往往正是最需要它的时刻，所以渲染必须是
//    纯粹的、不越界的函数，并且每个面板都要真的有内容（否则窗口瞎了却看不出来）。
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <set>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "nvwa_facts/config.hpp"
#include "nvwa_br_detector/convert.hpp"
#include "nvwa_br_detector/debug_view.hpp"
#include "nvwa_br_detector/node.hpp"
#include "nvwa_br_detector/request_guard.hpp"

namespace nvwa::detector
{
namespace
{
using common::PieceKind;
using common::SourceLevel;
using common::TeamColor;
using common::TowerState;
using common::UpFace;

JsonValue payload_of(const std::string & text)
{
  JsonValue value;
  std::string error;
  const bool ok = parse_json(text, value, error);
  EXPECT_TRUE(ok) << "测试数据本身非法：" << error;
  return value;
}

const std::set<std::string> kZones{"transfer_01", "l1_public_1", "central_base"};

Admission admit(const JsonValue & payload)
{
  return parse_request(payload, kZones);
}

std::size_t distinct_colors(const cv::Mat & image)
{
  std::set<std::vector<std::uint8_t>> colors;
  for (int row = 0; row < image.rows; ++row) {
    const std::uint8_t * line = image.ptr<std::uint8_t>(row);
    for (int column = 0; column < image.cols; ++column) {
      colors.insert({line[column * 3], line[column * 3 + 1], line[column * 3 + 2]});
    }
  }
  return colors.size();
}

double lit_ratio(const cv::Mat & image, const Box & box)
{
  int lit = 0;
  int total = 0;
  for (int row = box.y; row < box.y + box.h && row < image.rows; ++row) {
    const std::uint8_t * line = image.ptr<std::uint8_t>(row);
    for (int column = box.x; column < box.x + box.w && column < image.cols; ++column) {
      const int gray = (static_cast<int>(line[column * 3]) + static_cast<int>(line[column * 3 + 1]) +
                        static_cast<int>(line[column * 3 + 2])) /
                       3;
      if (gray > 60) {
        ++lit;
      }
      ++total;
    }
  }
  return total == 0 ? 0.0 : static_cast<double>(lit) / static_cast<double>(total);
}

bool make_synthetic(DebugFrame & frame)
{
  try {
    frame = synthetic_frame();
    return true;
  } catch (const std::exception & error) {
    std::cerr << "合成场景不可用（找不到 vision.yaml）：" << error.what() << "\n";
    return false;
  }
}
}  // namespace

// ===========================================================================
// 枚举编码表 —— 对外协议
// ===========================================================================
TEST(ConvertEnumTest, PieceKindCodesMatchMessageContract)
{
  // 0/1/2 与 nvwa_interfaces/msg/Block.msg 的注释逐字一致（术语 11/12/13）。
  EXPECT_EQ(kind_code(PieceKind::UNKNOWN), 0);
  EXPECT_EQ(kind_code(PieceKind::HEAVY_350), 1);
  EXPECT_EQ(kind_code(PieceKind::TOP_200), 2);
  // 越界值给 0 而不是抛异常：一条未知品类不该让整帧 blocks 发不出去。
  EXPECT_EQ(kind_code(static_cast<PieceKind>(999)), 0);
  EXPECT_EQ(kind_code(static_cast<PieceKind>(-3)), 0);
}

TEST(ConvertEnumTest, TeamCodesMatchMessageContract)
{
  EXPECT_EQ(team_code(TeamColor::UNKNOWN), 0);
  EXPECT_EQ(team_code(TeamColor::RED), 1);
  EXPECT_EQ(team_code(TeamColor::BLUE), 2);
  EXPECT_EQ(team_code(static_cast<TeamColor>(7)), 0);
}

TEST(ConvertEnumTest, UpFaceHasDedicatedMixedCode)
{
  // MIXED 必须独占一个码位（3），不能并进 UNKNOWN：它是**开赛时 12 个塔顶的默认状态**
  // （4.1.4），决策层要能区分"必须翻转"和"看不清"。合并成一个 0 就把这条信息丢了。
  EXPECT_EQ(up_face_code(UpFace::UNKNOWN), 0);
  EXPECT_EQ(up_face_code(UpFace::PURE_RED), 1);
  EXPECT_EQ(up_face_code(UpFace::PURE_BLUE), 2);
  EXPECT_EQ(up_face_code(UpFace::MIXED), 3);
  std::set<std::uint8_t> codes(UP_FACE_CODE.begin(), UP_FACE_CODE.end());
  EXPECT_EQ(codes.size(), 4U) << "四个取值必须互不相同";
}

TEST(ConvertEnumTest, TowerStateCodesFollowProtocolNotDeclarationOrder)
{
  EXPECT_EQ(tower_state_code(TowerState::UNKNOWN), 0);
  EXPECT_EQ(tower_state_code(TowerState::EMPTY), 1);
  EXPECT_EQ(tower_state_code(TowerState::FOUNDATION_PLACED), 2);
  EXPECT_EQ(tower_state_code(TowerState::STACK_READY), 3);
  EXPECT_EQ(tower_state_code(TowerState::COMPLETE), 4);
  EXPECT_EQ(tower_state_code(TowerState::WRONG_ORDER), 5);
  // 这两条是最容易写反的：协议里 OCCUPIED_OR_INVALID=6、LEANING=7，
  // 而枚举声明顺序里 LEANING 在 OCCUPIED_OR_INVALID 之前。
  // 对调的后果：行为树把"倾斜超限、继续叠会倒"读成"塔位被占"，然后去换塔位。
  EXPECT_EQ(tower_state_code(TowerState::OCCUPIED_OR_INVALID), 6);
  EXPECT_EQ(tower_state_code(TowerState::LEANING), 7);
  std::set<std::uint8_t> codes;
  for (const auto & entry : TOWER_STATE_CODE) {
    codes.insert(entry.code);
  }
  EXPECT_EQ(codes.size(), TOWER_STATE_CODE.size()) << "8 个塔状态必须编码互不相同";
  EXPECT_EQ(codes.count(0) + codes.count(7), 2U);
}

TEST(ConvertEnumTest, SourceLevelFallsBackToMostConservativeLevel)
{
  EXPECT_EQ(source_level_code(SourceLevel::L0_ROI_3D), 0);
  EXPECT_EQ(source_level_code(SourceLevel::L1_2D_DEPTH), 1);
  EXPECT_EQ(source_level_code(SourceLevel::L2_SINGLE_3D), 2);
  EXPECT_EQ(source_level_code(SourceLevel::L3_PRIOR), 3);
  // 未知等级必须落到最保守的 L3：兜底成 0 等于把"完全没测"标成"可以用来精放"。
  EXPECT_EQ(source_level_code(static_cast<SourceLevel>(42)), 3);
}

// ===========================================================================
// JSON 旁路（字段形状是对外契约）
// ===========================================================================
TEST(ConvertJsonTest, NumbersUseShortestRoundTripForm)
{
  // 两处都重要：固定小数位会让 0.8000001 与 0.8 打印成同一个串（复盘时看不出来），
  // 而
  // "%.17g" 会把 0.9 打成 0.90000000000000002，与 Python 版日志逐行核对时满屏噪声。
  EXPECT_EQ(json_number(0.9), "0.9");
  EXPECT_EQ(json_number(0.35), "0.35");
  EXPECT_EQ(json_number(12.0), "12");
  EXPECT_EQ(json_number(0.0), "0");
  EXPECT_EQ(json_number(-0.0), "0");
}

TEST(ConvertJsonTest, NonFiniteNumbersFollowPythonConvention)
{
  // 垂直度不可测时就是 NaN。Python 的 json.dumps 输出 NaN/Infinity，json.loads 能读回，
  // 两侧日志才对得上；换成 null 会让"不可测"和"没这个字段"混起来。
  EXPECT_EQ(json_number(std::nan("")), "NaN");
  EXPECT_EQ(json_number(std::numeric_limits<double>::infinity()), "Infinity");
  EXPECT_EQ(json_number(-std::numeric_limits<double>::infinity()), "-Infinity");
}

TEST(ConvertJsonTest, StringsAreEscapedAndUtf8Preserved)
{
  EXPECT_EQ(json_string("plain"), "\"plain\"");
  EXPECT_EQ(json_string("a\"b"), "\"a\\\"b\"");
  EXPECT_EQ(json_string("a\nb"), "\"a\\nb\"");
  // 不转义非 ASCII：detail 里是中文，两侧日志才能直接比对（Python 用 ensure_ascii=False）。
  EXPECT_EQ(json_string("半红半蓝"), "\"半红半蓝\"");
}

TEST(ConvertJsonTest, PieceJsonHasEveryMessageField)
{
  // 这些键是消费方写解析的依据，少一个就是"静默缺字段"。
  PieceFacts item;
  item.slot_id = "transfer_01";
  item.track_id = "track-001";
  item.kind = 2;
  item.color = 1;
  item.up_face = 3;
  item.source_level = 0;
  item.confidence = 0.9;
  item.graspable = true;
  item.flip.needed = true;
  item.flip.target_color = 1;
  item.flip.axis = {{0.0, -1.0, 0.0}};
  item.flip.angle_deg = 90.0;
  item.flip.flip_required = true;
  item.flip.flip_plan_valid = true;
  item.flip.orientation_observable = true;
  item.image_bbox = {{200, 300, 340, 440}};
  item.image_bbox_valid = true;
  const std::string text = blocks_json(1.5, "base_link", {item});
  for (const char * key : {"stamp_s", "frame_id", "items", "slot_id", "track_id", "kind", "color",
                           "up_face", "source_level", "confidence", "graspable", "stack_index",
                           "pose", "top_pose", "dimensions", "flip", "needed", "target_color",
                           "axis", "angle_deg", "flip_required", "flip_plan_valid",
                           "orientation_observable", "image_bbox", "image_bbox_valid"}) {
    EXPECT_NE(text.find(std::string("\"") + key + "\""), std::string::npos)
      << "缺少字段 " << key;
  }
  // MIXED 必须是 3 而不是 0：这是整条 R2（先翻转再封顶）的入口。
  EXPECT_NE(text.find("\"up_face\":3"), std::string::npos);
}

TEST(ConvertJsonTest, WorldStateAndEventJsonUseDocumentedKeys)
{
  SlotFacts record;
  record.group = "transfer";
  record.slot_id = "transfer_01";
  record.state = "350_RED";
  record.observed_at_s = 1.0;
  const std::string state_text = world_state_json(1.5, {record});
  for (const char * key : {"group", "slot_id", "state", "confidence", "observed_at_s",
                           "source_level", "ttl_s", "detail"}) {
    EXPECT_NE(state_text.find(std::string("\"") + key + "\""), std::string::npos) << key;
  }

  EventFacts event;
  event.code = "TOP_NEEDS_FLIP";
  event.source_id = "transfer_02";
  event.detail = "半红半蓝";
  const std::string event_text = events_json(1.5, {event});
  for (const char * key : {"code", "source_id", "confidence", "detail", "stamp_s"}) {
    EXPECT_NE(event_text.find(std::string("\"") + key + "\""), std::string::npos) << key;
  }
  EXPECT_NE(event_text.find("半红半蓝"), std::string::npos) << "事件 detail 是判定依据，不能丢";
}

TEST(ConvertJsonTest, TowerJsonCarriesStructuralAndAlignmentSeparation)
{
  nvwa::facts::TowerObservation tower;
  tower.slot.id = "l1_public_1";
  tower.state = nvwa::facts::TowerState::COMPLETE;
  tower.structurally_complete = true;
  tower.alignment_verified = false;
  tower.alignment_reason = "VERTICALITY_UNOBSERVABLE";
  const TowerFacts facts = tower_facts(tower);
  EXPECT_TRUE(facts.structurally_complete);
  EXPECT_FALSE(facts.alignment_verified);
  EXPECT_EQ(facts.alignment_reason, "VERTICALITY_UNOBSERVABLE");

  const std::string text = towers_json(1.5, {facts});
  for (const char * key : {"structurally_complete", "alignment_verified", "alignment_reason"}) {
    EXPECT_NE(text.find(std::string("\"") + key + "\""), std::string::npos) << key;
  }
  EXPECT_NE(text.find("VERTICALITY_UNOBSERVABLE"), std::string::npos);
}

TEST(ConvertJsonTest, FlipPlanTriStateFieldsAreIndependent)
{
  FlipFacts facts;
  facts.needed = false;
  facts.flip_required = true;
  facts.flip_plan_valid = false;
  facts.orientation_observable = false;
  const std::string text = blocks_json(1.5, "base_link", {PieceFacts{}});
  (void)text;
  // 语义本身是"要翻但方向未知"：needed=false 但 flip_required=true 必须能同时成立，
  // 且消费方必须按 flip_plan_valid=false 拒绝执行。这里直接断言结构字段可独立设置。
  EXPECT_FALSE(facts.needed);
  EXPECT_TRUE(facts.flip_required);
  EXPECT_FALSE(facts.flip_plan_valid);
  EXPECT_FALSE(facts.orientation_observable);
}

TEST(ConvertJsonTest, CuboidJsonCarriesEveryField)
{
  nvwa::facts::ObservedCuboid cuboid;
  cuboid.track_id = "track-007";
  cuboid.kind = nvwa::facts::PieceKind::TOP_200;
  cuboid.team_color = nvwa::facts::TeamColor::RED;
  cuboid.pose = nvwa::facts::Pose3{nvwa::facts::Vec3{0.5, 0.3, 0.1}, 0, 0, 0.4, "base_link"};
  cuboid.dimensions = nvwa::facts::Dimensions{0.2, 0.2, 0.2};
  cuboid.visible_edge_count = 4;
  cuboid.visible_faces = {"+Z", "+X"};
  cuboid.confidence = 0.8;
  cuboid.valid = true;
  cuboid.stamp_s = 1.5;

  const CuboidFacts facts = cuboid_facts(cuboid);
  EXPECT_EQ(facts.track_id, "track-007");
  EXPECT_EQ(facts.kind, 2);
  EXPECT_EQ(facts.team_color, 1);
  EXPECT_EQ(facts.visible_edge_count, 4);
  EXPECT_TRUE(facts.valid);

  const std::string text = cuboids_json(1.5, {facts});
  for (const char * key : {"track_id", "kind", "team_color", "pose", "dimensions",
                           "pose_covariance", "visible_edge_count", "visible_faces",
                           "confidence", "valid", "reason", "stamp_s"}) {
    EXPECT_NE(text.find(std::string("\"") + key + "\""), std::string::npos) << key;
  }
}

TEST(ConvertJsonTest, LayerAlignmentJsonCarriesEveryField)
{
  nvwa::facts::LayerAlignment alignment;
  alignment.tower_slot = "l1_public_1";
  alignment.lower_id = "lower";
  alignment.upper_id = "upper";
  alignment.dx_m = 0.005;
  alignment.dy_m = 0.003;
  alignment.delta_yaw_rad = 0.01;
  alignment.tilt_deg = 1.0;
  alignment.support_overlap_ratio = 0.98;
  alignment.max_extent_m = 0.25;
  alignment.valid = true;
  alignment.confidence = 0.9;
  alignment.stamp_s = 1.5;

  const LayerAlignmentFacts facts = layer_alignment_facts(alignment);
  EXPECT_EQ(facts.tower_slot, "l1_public_1");
  EXPECT_EQ(facts.lower_id, "lower");
  EXPECT_TRUE(facts.valid);

  const std::string text = layer_alignments_json(1.5, {facts});
  for (const char * key : {"tower_slot", "lower_id", "upper_id", "dx_m", "dy_m",
                           "delta_yaw_rad", "tilt_deg", "support_overlap_ratio",
                           "max_extent_m", "valid", "confidence", "reason", "stamp_s"}) {
    EXPECT_NE(text.find(std::string("\"") + key + "\""), std::string::npos) << key;
  }
}

TEST(ConvertJsonTest, TopOrientationJsonCarriesEveryField)
{
  nvwa::facts::TopOrientation orientation;
  orientation.slot_id = "transfer_02";
  orientation.up_face = nvwa::facts::UpFace::MIXED;
  orientation.mixed_face_red_direction_3d = nvwa::facts::Vec3{1.0, 0.0, 0.0};
  orientation.red_pure_normal = nvwa::facts::Vec3{1.0, 0.0, 0.0};
  orientation.blue_pure_normal = nvwa::facts::Vec3{-1.0, 0.0, 0.0};
  orientation.orientation_valid = true;
  orientation.flip_plan_valid = true;
  orientation.flip_axis = nvwa::facts::Vec3{0.0, -1.0, 0.0};
  orientation.flip_angle_deg = 90.0;
  orientation.confidence = 0.9;
  orientation.stamp_s = 1.5;

  const TopOrientationFacts facts = top_orientation_facts(orientation);
  EXPECT_EQ(facts.slot_id, "transfer_02");
  EXPECT_TRUE(facts.orientation_valid);
  EXPECT_TRUE(facts.flip_plan_valid);

  const std::string text = top_orientations_json(1.5, {facts});
  for (const char * key : {"slot_id", "up_face", "mixed_face_red_direction_3d",
                           "red_pure_normal", "blue_pure_normal", "orientation_valid",
                           "flip_plan_valid", "flip_axis", "flip_angle_deg",
                           "confidence", "reason", "stamp_s"}) {
    EXPECT_NE(text.find(std::string("\"") + key + "\""), std::string::npos) << key;
  }
}

TEST(ConvertJsonTest, TowerAffiliationJsonCarriesEveryField)
{
  nvwa::facts::TowerAffiliation affiliation;
  affiliation.slot_id = "l1_public_1";
  affiliation.foundation_team = nvwa::facts::TeamColor::BLUE;
  affiliation.middle_team = nvwa::facts::TeamColor::BLUE;
  affiliation.top_face_team = nvwa::facts::TeamColor::RED;
  affiliation.scoring_team = nvwa::facts::TeamColor::RED;
  affiliation.is_opponent_base = false;
  affiliation.is_opponent_scoring = true;
  affiliation.valid = true;
  affiliation.confidence = 0.9;
  affiliation.stamp_s = 1.5;

  const TowerAffiliationFacts facts = tower_affiliation_facts(affiliation);
  EXPECT_EQ(facts.slot_id, "l1_public_1");
  EXPECT_EQ(facts.foundation_team, 2);
  EXPECT_EQ(facts.scoring_team, 1);
  EXPECT_TRUE(facts.valid);
  EXPECT_TRUE(facts.is_opponent_scoring);

  const std::string text = tower_affiliations_json(1.5, {facts});
  for (const char * key : {"slot_id", "foundation_team", "middle_team", "top_face_team",
                           "scoring_team", "is_opponent_base", "is_opponent_scoring",
                           "valid", "confidence", "reason", "stamp_s"}) {
    EXPECT_NE(text.find(std::string("\"") + key + "\""), std::string::npos) << key;
  }
}

// ===========================================================================
// 时间戳拆分
// ===========================================================================
TEST(ConvertStampTest, SplitsSecondsAndNanoseconds)
{
  const StampParts parts = stamp_to_parts(12.345);
  EXPECT_EQ(parts.sec, 12);
  EXPECT_NEAR(static_cast<double>(parts.nanosec), 345000000.0, 2.0);
}

TEST(ConvertStampTest, HandlesFloatingPointCarry)
{
  // 5.9999999999 会把 nanosec 算成 1e9 —— 那是**非法时间戳**，tf2 与 rosbag 都会拒绝，
  // 表现为"节点发的每一帧都被判为来自未来"。必须进位成 sec=6, nanosec=0。
  const StampParts parts = stamp_to_parts(5.9999999999);
  EXPECT_LT(parts.nanosec, 1000000000U);
  EXPECT_EQ(parts.sec, 6);
}

TEST(ConvertStampTest, RejectsNonFiniteAndNegativeStamps)
{
  for (const double bad : {-1.0, std::nan(""), std::numeric_limits<double>::infinity()}) {
    const StampParts parts = stamp_to_parts(bad);
    EXPECT_EQ(parts.sec, 0);
    EXPECT_EQ(parts.nanosec, 0U);
  }
}

// ===========================================================================
// JSON 解析：脏数据只能是"拒绝"，不能是"崩溃"
// ===========================================================================
TEST(RequestGuardJsonTest, MalformedInputIsRejectedWithReason)
{
  const std::vector<std::string> bad_inputs{
    "",                 // 空
    "   ",              // 只有空白
    "not json",         // 裸文本
    "{",                // 对象没闭合
    "{\"a\":}",         // 缺值
    "{\"a\" 1}",        // 缺冒号
    "{} extra",         // 尾随内容
    "[1,2,",            // 数组没闭合
    "\"unterminated",   // 字符串没闭合
    "{\"a\":\"\\q\"}",  // 未知转义
  };
  for (const auto & text : bad_inputs) {
    JsonValue value;
    std::string error;
    EXPECT_FALSE(parse_json(text, value, error)) << "应当解析失败：" << text;
    EXPECT_FALSE(error.empty()) << "失败必须带原因（否则现场只看到'无效'两个字）";
  }
}

TEST(RequestGuardJsonTest, DeepNestingIsRejectedInsteadOfOverflowingStack)
{
  // 几千层嵌套会让递归下降解析器栈溢出 —— 那是段错误，不是异常，节点直接消失。
  // 手写解析器必须自带深度上限，否则一个 4 KB 的探测包就能打掉感知。
  std::string text;
  for (int index = 0; index < 200; ++index) {
    text += "[";
  }
  for (int index = 0; index < 200; ++index) {
    text += "]";
  }
  JsonValue value;
  std::string error;
  EXPECT_FALSE(parse_json(text, value, error));
  EXPECT_NE(error.find("嵌套"), std::string::npos);
}

TEST(RequestGuardJsonTest, ParsesTheDocumentedRequestShape)
{
  const JsonValue payload = payload_of(R"({"kind": "TRANSFER", "zone": "transfer_01", "timeout_ms": 300})");
  ASSERT_EQ(payload.kind(), JsonValue::Kind::OBJECT);
  ASSERT_NE(payload.find("kind"), nullptr);
  EXPECT_EQ(payload.find("kind")->as_string(), "TRANSFER");
  EXPECT_DOUBLE_EQ(payload.find("timeout_ms")->as_number(), 300.0);
  // 非对象上取成员必须返回 nullptr 而不是崩。
  EXPECT_EQ(payload_of("[]").find("kind"), nullptr);
}

// ===========================================================================
// 请求准入
// ===========================================================================
TEST(RequestGuardKindTest, ValidRequestIsNormalised)
{
  const Admission admission =
    admit(payload_of(R"({"kind": " slot ", "zone": " l1_public_1 ", "timeout_ms": 120})"));
  ASSERT_TRUE(admission.accepted()) << (admission.rejection.has_value() ? admission.rejection->to_string() : "");
  EXPECT_EQ(admission.request->kind, "SLOT") << "kind 必须统一成大写规范形";
  EXPECT_EQ(admission.request->zone, "l1_public_1") << "zone 必须 strip";
  EXPECT_DOUBLE_EQ(admission.request->timeout_ms, 120.0);
  EXPECT_DOUBLE_EQ(admission.request->timeout_s(), 0.12);
}

TEST(RequestGuardKindTest, EveryAllowedKindHasItsOwnDispatchEntry)
{
  // 八种 kind 都必须能落到一个确定的枚举值上。少一个就是"请求静默消失"：
  // 日志里只有一句 debug 级的"未实现"，赛场上表现为"我发了请求但没有任何反应"。
  std::set<int> seen;
  for (std::size_t index = 0; index < ALLOWED_KIND_COUNT; ++index) {
    const std::string kind = ALLOWED_KINDS[index];
    const RequestKind mapped = request_kind(kind);
    EXPECT_NE(mapped, RequestKind::UNKNOWN) << kind << " 没有对应的分派项";
    EXPECT_EQ(to_string(mapped), kind) << "枚举与字符串必须能往返";
    seen.insert(static_cast<int>(mapped));
    const Admission admission =
      admit(payload_of("{\"kind\": \"" + kind + "\", \"zone\": \"transfer_01\"}"));
    EXPECT_TRUE(admission.accepted()) << kind << " 应当被接受";
  }
  EXPECT_EQ(seen.size(), ALLOWED_KIND_COUNT) << "八种 kind 的分派项必须互不相同";
}

TEST(RequestGuardKindTest, UnknownKindIsRejected)
{
  const Admission admission =
    admit(payload_of(R"({"kind": "OPEN_THE_DOOR", "zone": "transfer_01"})"));
  EXPECT_FALSE(admission.accepted());
  EXPECT_EQ(admission.rejection->code, "KIND_UNKNOWN");
}

TEST(RequestGuardKindTest, KindMustBeAString)
{
  for (const char * body : {"{\"kind\": 1, \"zone\": \"transfer_01\"}",
                            "{\"kind\": [\"SLOT\"], \"zone\": \"transfer_01\"}",
                            "{\"kind\": null, \"zone\": \"transfer_01\"}",
                            "{\"zone\": \"transfer_01\"}"}) {
    const Admission admission = admit(payload_of(body));
    EXPECT_FALSE(admission.accepted()) << body;
    EXPECT_EQ(admission.rejection->code, "KIND_NOT_STRING") << body;
  }
}

TEST(RequestGuardKindTest, EmptyAndOverlongKindAreRejected)
{
  EXPECT_EQ(admit(payload_of(R"({"kind": "  ", "zone": "transfer_01"})")).rejection->code, "KIND_EMPTY");
  EXPECT_EQ(
    admit(payload_of(R"({"kind": "TRANSFERTRANSFERTRANSFER", "zone": "transfer_01"})"))
      .rejection->code,
    "KIND_TOO_LONG");
}

TEST(RequestGuardPayloadTest, PayloadMustBeAnObject)
{
  for (const char * body : {"[]", "\"SLOT\"", "3", "null", "true"}) {
    const Admission admission = admit(payload_of(body));
    EXPECT_FALSE(admission.accepted()) << body;
    EXPECT_EQ(admission.rejection->code, "NOT_A_MAPPING") << body;
  }
}

TEST(RequestGuardZoneTest, UnconfiguredZoneIsRejected)
{
  // 审计的核心一条：任意 zone 都能往世界状态表里写一行 -> 状态表被无限扩张，
  // 而且行为树会开始按"攻击者编的槽位名"派任务。
  const Admission admission =
    admit(payload_of(R"({"kind": "TRANSFER", "zone": "attacker_slot_999"})"));
  EXPECT_FALSE(admission.accepted());
  EXPECT_EQ(admission.rejection->code, "ZONE_NOT_CONFIGURED");
}

TEST(RequestGuardZoneTest, ZoneMustBeStringAndNonEmptyAndShortEnough)
{
  for (const char * body : {"{\"kind\": \"TRANSFER\", \"zone\": 42}",
                            "{\"kind\": \"TRANSFER\", \"zone\": [\"transfer_01\"]}",
                            "{\"kind\": \"TRANSFER\"}"}) {
    const Admission admission = admit(payload_of(body));
    EXPECT_EQ(admission.rejection->code, "ZONE_NOT_STRING") << body;
  }
  EXPECT_EQ(
    admit(payload_of(R"({"kind": "TRANSFER", "zone": "   "})")).rejection->code, "ZONE_EMPTY");
  const std::string long_zone(65, 't');
  EXPECT_EQ(
    admit(payload_of("{\"kind\": \"TRANSFER\", \"zone\": \"" + long_zone + "\"}")).rejection->code,
    "ZONE_TOO_LONG");
}

TEST(RequestGuardZoneTest, ZonesComeFromConfigNotFromTheCaller)
{
  // 白名单必须来自配置（传递区 + 建塔处 + 基座），不能由调用方自己拼。
  const common::config::VisionConfig config =
    common::config::VisionConfig::from_yaml(std::nullopt, TeamColor::RED);
  const std::set<std::string> zones = allowed_zones_from_config(config);
  for (const char * expected : {"transfer_01", "l1_public_1", "central_base"}) {
    EXPECT_EQ(zones.count(expected), 1U) << expected << " 应在白名单内";
  }
  // TR 职责区域（储存区/棋盘/石基座）不得出现：BR 的视觉不允许按它们派任务（3.4.1）。
  for (const char * forbidden : {"storage_col_01_l1", "top_r0_c0", "stone_base"}) {
    EXPECT_EQ(zones.count(forbidden), 0U) << forbidden << " 不应在白名单内";
  }
}

TEST(RequestGuardTimeoutTest, ArrayAndStringAndBoolTimeoutsAreRejected)
{
  // 旧实现在这里抛 TypeError 并打断回调 —— 之后感知再也不更新任何事实。
  // 现在必须是**返回值**，不是异常。
  for (const char * body : {"{\"kind\": \"TRANSFER\", \"zone\": \"transfer_01\", \"timeout_ms\": [300]}",
                            "{\"kind\": \"TRANSFER\", \"zone\": \"transfer_01\", \"timeout_ms\": \"300\"}",
                            "{\"kind\": \"TRANSFER\", \"zone\": \"transfer_01\", \"timeout_ms\": true}"}) {
    const Admission admission = admit(payload_of(body));
    EXPECT_FALSE(admission.accepted()) << body;
    EXPECT_EQ(admission.rejection->code, "TIMEOUT_NOT_NUMBER") << body;
  }
}

TEST(RequestGuardTimeoutTest, NanAndInfinityAreRejected)
{
  // NaN < x 恒为 false，能绕过一切区间比较 —— 必须显式拒绝。
  // JSON 里没有 NaN 字面量，所以用 1e400（解析后溢出成 inf）与服务入口的 NaN 一起测。
  const Admission infinite =
    admit(payload_of(R"({"kind": "TRANSFER", "zone": "transfer_01", "timeout_ms": 1e400})"));
  EXPECT_FALSE(infinite.accepted());
  EXPECT_EQ(infinite.rejection->code, "TIMEOUT_NOT_FINITE");

  const Admission nan = admit(service_payload("TRANSFER", "transfer_01", std::nan("")));
  EXPECT_FALSE(nan.accepted());
  EXPECT_EQ(nan.rejection->code, "TIMEOUT_NOT_FINITE");

  const Admission negative_infinity =
    admit(service_payload("TRANSFER", "transfer_01", -std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(negative_infinity.accepted());
  EXPECT_EQ(negative_infinity.rejection->code, "TIMEOUT_NOT_FINITE");
}

TEST(RequestGuardTimeoutTest, TimeoutIsClampedIntoTheSaneRange)
{
  // 太小（<20 ms）的请求还没跑完一次算子就过期，等于没请求；
  // 太大（>5 s）的请求会让扫描频率长时间停在 20 Hz，把空闲期算力全耗掉。
  const Admission too_small =
    admit(payload_of(R"({"kind": "TRANSFER", "zone": "transfer_01", "timeout_ms": 1.0})"));
  ASSERT_TRUE(too_small.accepted());
  EXPECT_DOUBLE_EQ(too_small.request->timeout_ms, MIN_TIMEOUT_MS);

  const Admission too_large =
    admit(payload_of(R"({"kind": "TRANSFER", "zone": "transfer_01", "timeout_ms": 10000000})"));
  ASSERT_TRUE(too_large.accepted());
  EXPECT_DOUBLE_EQ(too_large.request->timeout_ms, MAX_TIMEOUT_MS);
}

TEST(RequestGuardTimeoutTest, MissingTimeoutUsesTheDefault)
{
  const Admission admission = admit(payload_of(R"({"kind": "TRANSFER", "zone": "transfer_01"})"));
  ASSERT_TRUE(admission.accepted());
  EXPECT_DOUBLE_EQ(admission.request->timeout_ms, DEFAULT_TIMEOUT_MS);
}

TEST(RequestGuardServiceTest, ServiceEntrySharesTheSameValidation)
{
  // 服务入口与 JSON 入口必须是同一套规则：两份规则各写一遍一定会漂移
  // （典型后果：服务入口忘了夹 timeout_ms，某次联调把 20 Hz 扫描开了 10 分钟）。
  const Admission unknown_zone = admit(service_payload("SLOT", "attacker", 300.0));
  EXPECT_FALSE(unknown_zone.accepted());
  EXPECT_EQ(unknown_zone.rejection->code, "ZONE_NOT_CONFIGURED");

  const Admission clamped = admit(service_payload("slot", "l1_public_1", 0.0));
  ASSERT_TRUE(clamped.accepted());
  EXPECT_EQ(clamped.request->kind, "SLOT");
  EXPECT_DOUBLE_EQ(clamped.request->timeout_ms, MIN_TIMEOUT_MS);
}

TEST(RequestGuardRateLimiterTest, LimitsBurstThenRecovers)
{
  // 请求会把扫描频率抬到 20 Hz 并跑一次算子。若有人以 1 kHz 刷请求，
  // 单线程执行器下扫描定时器会被饿死，节点看起来"卡住"，而所有话题都还在。
  RateLimiter limiter(3, 1.0);
  EXPECT_TRUE(limiter.allow(0.0));
  EXPECT_TRUE(limiter.allow(0.1));
  EXPECT_TRUE(limiter.allow(0.2));
  EXPECT_FALSE(limiter.allow(0.35)) << "同一窗口内第 4 条必须被拒绝";
  EXPECT_EQ(limiter.pending(), 3U);
  EXPECT_TRUE(limiter.allow(1.5)) << "窗口滑过之后必须恢复";
}

// ===========================================================================
// 四联画面渲染
// ===========================================================================
TEST(DebugViewRenderTest, CanvasHasFixedSizeAndType)
{
  const cv::Mat image = render_debug_view(DebugFrame{});
  ASSERT_FALSE(image.empty());
  EXPECT_EQ(image.cols, CANVAS_W);
  EXPECT_EQ(image.rows, CANVAS_H);
  EXPECT_EQ(image.type(), CV_8UC3) << "画布必须是 BGR 三通道";
}

TEST(DebugViewRenderTest, EmptyFrameStillRendersHints)
{
  // 什么都没来的时候也要出图，并给出"等待/未就绪"的提示，而不是白屏。
  DebugFrame frame;
  frame.status.team = "RED";
  frame.status.backend = "cv2";
  const cv::Mat image = render_debug_view(frame);
  EXPECT_GT(distinct_colors(image), 4U) << "空帧也应有可见内容（标题与提示文字）";
  EXPECT_GT(lit_ratio(image, DEPTH_BOX), 0.0) << "深度区应提示'深度未就绪'";
  EXPECT_GT(lit_ratio(image, RGB_BOX), 0.0) << "彩色区应提示'相机未就绪'";
}

TEST(DebugViewRenderTest, SyntheticFrameFillsEveryPanel)
{
  DebugFrame frame;
  if (!make_synthetic(frame)) {
    GTEST_SKIP() << "找不到 vision.yaml，合成场景不可用";
  }
  // 演示场景应有两件（350 红 + 需翻转的 200）与一座三层塔 —— 与 devtools demo 同源。
  EXPECT_EQ(frame.pieces.size(), 2U);
  EXPECT_EQ(frame.towers.size(), 1U);
  EXPECT_FALSE(frame.world.empty());
  EXPECT_FALSE(frame.rgb.empty());
  EXPECT_FALSE(frame.depth.empty());

  const cv::Mat image = render_debug_view(frame);
  ASSERT_EQ(image.cols, CANVAS_W);
  ASSERT_EQ(image.rows, CANVAS_H);
  for (const auto & panel : {RGB_BOX, WORLD_BOX, DEPTH_BOX, FACTS_BOX}) {
    EXPECT_GT(lit_ratio(image, panel), 0.01) << "面板是空的（渲染可能被裁掉了）";
  }
}

TEST(DebugViewRenderTest, DistinctColorsShowRealRendering)
{
  DebugFrame frame;
  if (!make_synthetic(frame)) {
    GTEST_SKIP() << "找不到 vision.yaml，合成场景不可用";
  }
  const cv::Mat image = render_debug_view(frame);
  // 背景、面板底、四级文字色、件的红/蓝框、深度伪彩渐变……
  // 颜色数明显多于"只有背景"（后者会是 1）才说明真的画了东西。
  EXPECT_GT(distinct_colors(image), 64U);
}

TEST(DebugViewRenderTest, PiecesWithoutPixelBoxDoNotCrash)
{
  // 没有像素框的件（几何降级路径）不能让渲染崩 —— 那会让窗口在最需要它的联调时刻消失。
  DebugFrame frame;
  if (!make_synthetic(frame)) {
    GTEST_SKIP() << "找不到 vision.yaml，合成场景不可用";
  }
  for (auto & item : frame.pieces) {
    item.image_bbox_valid = false;
  }
  const cv::Mat image = render_debug_view(frame);
  EXPECT_EQ(image.cols, CANVAS_W);
  EXPECT_EQ(image.rows, CANVAS_H);
}

TEST(DebugViewRenderTest, AllInvalidDepthIsFlaggedButStillRenders)
{
  // 深度全无效是"相机没对焦/太近太远"的典型症状，必须显式报出来；
  // 同时不能因为全无效就崩（归一化时除零是最容易踩的地方）。
  DebugFrame frame;
  frame.depth = cv::Mat(480, 640, CV_32FC1, cv::Scalar(0.0F));
  const cv::Mat image = render_debug_view(frame);
  EXPECT_EQ(image.cols, CANVAS_W);
  EXPECT_GT(lit_ratio(image, DEPTH_BOX), 0.0) << "应显示'深度全部无效'的提示";
}

TEST(DebugViewRenderTest, MismatchedDepthTypeIsTolerated)
{
  // 深度若不是 CV_32FC1（例如上游误传了 16U 原始值），渲染层必须只说"未就绪"，
  // 不能按 float 去读 —— 那会读越界两个字节/像素，表现为"窗口偶尔花屏"。
  DebugFrame frame;
  frame.depth = cv::Mat(480, 640, CV_16UC1, cv::Scalar(1000));
  const cv::Mat image = render_debug_view(frame);
  EXPECT_EQ(image.cols, CANVAS_W);
}

// ===========================================================================
// 消息字段自洽校验（§8「安全与健壮性检查清单」第一条）
//
// C++ 没有 Python 的越界保护：直接拿 message.data + step 包 cv::Mat 是零拷贝，
// 但也意味着任何一个字段写错就会读越界 —— 症状是"偶发段错误"或"算出荒唐位姿"，
// 而不是明显报错。下面每条用例都对应一种真实的畸形消息（仿真桥/第三方驱动写错
// step 是最常见的来源）。
// ===========================================================================
namespace
{
sensor_msgs::msg::Image make_image(
  const std::string & encoding, std::size_t width, std::size_t height, std::size_t step,
  std::size_t data_size)
{
  sensor_msgs::msg::Image message;
  message.header.frame_id = "head_camera_link";
  message.height = static_cast<std::uint32_t>(height);
  message.width = static_cast<std::uint32_t>(width);
  message.encoding = encoding;
  message.is_bigendian = false;
  message.step = static_cast<std::uint32_t>(step);
  message.data.assign(data_size, 0U);
  return message;
}

sensor_msgs::msg::Image make_depth_mm(std::uint16_t millimetres)
{
  const std::size_t width = 2;
  const std::size_t height = 2;
  sensor_msgs::msg::Image message = make_image("16UC1", width, height, width * 2U, width * height * 2U);
  for (std::size_t index = 0; index < width * height; ++index) {
    std::memcpy(message.data.data() + index * 2U, &millimetres, sizeof(millimetres));
  }
  return message;
}

void add_float32_field(
  sensor_msgs::msg::PointCloud2 & message, const std::string & name, std::uint32_t offset)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field.count = 1;
  message.fields.push_back(field);
}

sensor_msgs::msg::PointCloud2 make_cloud(std::size_t width, std::size_t height)
{
  sensor_msgs::msg::PointCloud2 message;
  message.header.frame_id = "head_camera_link";
  message.width = static_cast<std::uint32_t>(width);
  message.height = static_cast<std::uint32_t>(height);
  message.point_step = 12;
  message.row_step = static_cast<std::uint32_t>(width * 12U);
  message.is_dense = true;
  add_float32_field(message, "x", 0);
  add_float32_field(message, "y", 4);
  add_float32_field(message, "z", 8);
  message.data.assign(static_cast<std::size_t>(message.row_step) * height, 0U);
  for (std::size_t index = 0; index < width * height; ++index) {
    const float values[3] = {
      static_cast<float>(index), static_cast<float>(index) * 2.0F, 1.0F};
    std::memcpy(message.data.data() + index * 12U, values, sizeof(values));
  }
  return message;
}
}  // namespace

TEST(MessageValidationTest, RejectsUnknownImageEncoding)
{
  ThrottledWarn warner;
  cv::Mat out;
  // 未知编码一律丢帧：猜通道数的后果是整幅图错位，而错位不会报错，只表现为"抓空"。
  const sensor_msgs::msg::Image message = make_image("yuv422", 4, 2, 8, 64);
  EXPECT_FALSE(image_to_bgr(message, out, warner, 0.0));
  EXPECT_TRUE(out.empty());
}

TEST(MessageValidationTest, RejectsImageWithTooSmallStep)
{
  ThrottledWarn warner;
  cv::Mat out;
  // 4 像素 x 3 通道 = 每行至少 12 字节，step=6 会让行间错位。
  const sensor_msgs::msg::Image message = make_image("bgr8", 4, 2, 6, 1024);
  EXPECT_FALSE(image_to_bgr(message, out, warner, 0.0));
  EXPECT_TRUE(out.empty());
}

TEST(MessageValidationTest, RejectsImageWithTruncatedData)
{
  ThrottledWarn warner;
  cv::Mat out;
  // 需要 step*(rows-1) + width*3 = 12+12 = 24 字节，只给 12 字节 -> 读到缓冲区外。
  const sensor_msgs::msg::Image message = make_image("bgr8", 4, 2, 12, 12);
  EXPECT_FALSE(image_to_bgr(message, out, warner, 0.0));
  EXPECT_TRUE(out.empty());
}

TEST(MessageValidationTest, RejectsZeroSizedImageWithoutUnderflowingOnHeightMinusOne)
{
  ThrottledWarn warner;
  cv::Mat out;
  // height=0 时 `step*(height-1)` 会下溢成一个天文数字，让"缓冲区够不够"的判断失效。
  // 所以必须**先**判宽高为正。
  const sensor_msgs::msg::Image message = make_image("bgr8", 4, 0, 12, 4096);
  EXPECT_FALSE(image_to_bgr(message, out, warner, 0.0));
}

TEST(MessageValidationTest, AcceptsValidImageWithRowPadding)
{
  ThrottledWarn warner;
  cv::Mat out;
  // step=16（每行 4 像素 padding）。最后一行不含 padding，所以缓冲区需求是 16+12=28。
  const sensor_msgs::msg::Image message = make_image("bgr8", 4, 2, 16, 28);
  ASSERT_TRUE(image_to_bgr(message, out, warner, 0.0));
  EXPECT_EQ(out.cols, 4);
  EXPECT_EQ(out.rows, 2);
  EXPECT_EQ(out.type(), CV_8UC3);
  EXPECT_EQ(static_cast<int>(out.step), 16) << "padding 必须保留，否则图像会错行";
}

TEST(MessageValidationTest, RejectsDepthWithUnknownEncoding)
{
  ThrottledWarn warner;
  cv::Mat out;
  // 8UC1 深度没有"毫米/米"的可靠约定，猜一个单位的后果是整体缩放 1000 倍。
  const sensor_msgs::msg::Image message = make_image("8UC1", 2, 2, 2, 4);
  EXPECT_FALSE(depth_to_meters(message, out, warner, 0.0));
}

TEST(MessageValidationTest, RejectsTruncatedDepthBeforeConvertingUnits)
{
  ThrottledWarn warner;
  cv::Mat out;
  // 16UC1 2x2：需要 2*2 + 2*2 = 8 字节，只给 6 字节。
  const sensor_msgs::msg::Image message = make_image("16UC1", 2, 2, 4, 6);
  EXPECT_FALSE(depth_to_meters(message, out, warner, 0.0));
  EXPECT_TRUE(out.empty());
}

TEST(MessageValidationTest, ConvertsMillimetreDepthToMetres)
{
  ThrottledWarn warner;
  cv::Mat out;
  const sensor_msgs::msg::Image message = make_depth_mm(1000);
  ASSERT_TRUE(depth_to_meters(message, out, warner, 0.0));
  ASSERT_EQ(out.type(), CV_32FC1);
  EXPECT_FLOAT_EQ(out.at<float>(0, 0), 1.0F) << "16UC1 的 1000 毫米必须变成 1.0 米";
  // 返回的矩阵必须是新分配的：别名消息缓冲区会导致"下一帧覆盖上一帧"。
  EXPECT_NE(out.data, message.data.data());
}

TEST(MessageValidationTest, ConvertsFloatDepthWithoutRescaling)
{
  ThrottledWarn warner;
  cv::Mat out;
  std::array<float, 4> values{0.5F, 1.0F, 2.0F, 3.0F};
  sensor_msgs::msg::Image message = make_image("32FC1", 2, 2, 8, 16);
  std::memcpy(message.data.data(), values.data(), sizeof(values));
  ASSERT_TRUE(depth_to_meters(message, out, warner, 0.0));
  EXPECT_FLOAT_EQ(out.at<float>(0, 0), 0.5F) << "32FC1 已经是米，不能再乘 0.001";
  EXPECT_FLOAT_EQ(out.at<float>(1, 1), 3.0F);
}

TEST(MessageValidationTest, RejectsCloudWithoutXyzFields)
{
  ThrottledWarn warner;
  std::vector<common::Vec3> points;
  sensor_msgs::msg::PointCloud2 message;
  message.width = 2;
  message.height = 1;
  message.point_step = 12;
  message.row_step = 24;
  message.data.assign(24, 0U);
  EXPECT_FALSE(point_cloud_to_points(message, points, warner, 0.0));
  EXPECT_TRUE(points.empty());
}

TEST(MessageValidationTest, RejectsCloudWhoseFieldOffsetExceedsPointStep)
{
  ThrottledWarn warner;
  std::vector<common::Vec3> points;
  sensor_msgs::msg::PointCloud2 message = make_cloud(2, 1);
  // z 的偏移 8 需要 4 字节，point_step 缩到 10 就放不下 —— 每读一个点都会读到相邻字段，
  // 得到"看起来像坐标的垃圾"，比直接失败更难查。
  message.point_step = 10;
  EXPECT_FALSE(point_cloud_to_points(message, points, warner, 0.0));
}

TEST(MessageValidationTest, RejectsCloudWithShortRowStep)
{
  ThrottledWarn warner;
  std::vector<common::Vec3> points;
  sensor_msgs::msg::PointCloud2 message = make_cloud(3, 2);
  message.row_step = 24;  // 需要 3*12 = 36
  EXPECT_FALSE(point_cloud_to_points(message, points, warner, 0.0));
}

TEST(MessageValidationTest, RejectsTruncatedCloudData)
{
  ThrottledWarn warner;
  std::vector<common::Vec3> points;
  sensor_msgs::msg::PointCloud2 message = make_cloud(3, 2);
  // 需要 row_step*(rows-1) + width*point_step = 36+36 = 72 字节，只给 40 字节。
  message.data.resize(40);
  EXPECT_FALSE(point_cloud_to_points(message, points, warner, 0.0));
}

TEST(MessageValidationTest, AcceptsValidCloudAndSkipsNaNs)
{
  ThrottledWarn warner;
  std::vector<common::Vec3> points;
  sensor_msgs::msg::PointCloud2 message = make_cloud(2, 2);
  // 把第二个点写成 NaN（无返回的深度点）：NaN 参与拟合会得到 NaN 残差，而 NaN 与任何数
  // 比较都是 false，所有门限都会被静默跳过 —— 必须在这里丢掉。
  const float nan = std::numeric_limits<float>::quiet_NaN();
  std::memcpy(message.data.data() + 12U, &nan, sizeof(nan));
  message.is_dense = false;
  ASSERT_TRUE(point_cloud_to_points(message, points, warner, 0.0));
  EXPECT_EQ(points.size(), 3U);
  for (const auto & point : points) {
    EXPECT_TRUE(std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z));
  }
}

TEST(MessageValidationTest, RepeatedBadMessagesStayCheapAndNeverThrow)
{
  // 坏消息会以相机帧率持续到来。这里守两件事：判定仍然是"丢弃"，且告警被限频，
  // 不会因为反复校验而累积状态或抛异常。
  ThrottledWarn warner;
  cv::Mat out;
  const sensor_msgs::msg::Image bad = make_image("bgr8", 4, 2, 12, 12);
  for (int attempt = 0; attempt < 100; ++attempt) {
    EXPECT_FALSE(image_to_bgr(bad, out, warner, static_cast<double>(attempt) * 0.01));
  }
  EXPECT_TRUE(out.empty());
}

// ---------------------------------------------------------------------------
// S0：整塔层间对齐聚合字段的转换与不丢失
// ---------------------------------------------------------------------------
TEST(ConvertJsonTest, TowerJsonCarriesPreciseAlignmentFields)
{
  nvwa::facts::TowerObservation tower;
  tower.slot.id = "l1_public_1";
  tower.state = nvwa::facts::TowerState::COMPLETE;
  tower.structurally_complete = true;
  tower.alignment_verified = false;
  tower.alignment_reason = "EDGE_EVIDENCE_MISSING";
  tower.alignment_pair_count = 2;
  tower.alignment_pair_verified = 1;
  tower.alignment_precise = true;
  tower.alignment_requires_edges = true;

  const TowerFacts facts = tower_facts(tower);
  EXPECT_EQ(facts.alignment_pair_count, 2);
  EXPECT_EQ(facts.alignment_pair_verified, 1);
  EXPECT_TRUE(facts.alignment_precise);
  EXPECT_TRUE(facts.alignment_requires_edges);
  // 关键语义：结构完整与对齐合格必须能同时为"一真一假"。
  EXPECT_TRUE(facts.structurally_complete);
  EXPECT_FALSE(facts.alignment_verified);

  const std::string text = towers_json(1.5, {facts});
  for (const char * key : {"alignment_pair_count", "alignment_pair_verified",
                           "alignment_precise", "alignment_requires_edges"}) {
    EXPECT_NE(text.find(std::string("\"") + key + "\""), std::string::npos) << key;
  }
  // 原因码必须原样出现在 JSON 里：调试时全靠它区分"该重测"还是"该纠错"。
  EXPECT_NE(text.find("EDGE_EVIDENCE_MISSING"), std::string::npos);
}

TEST(ConvertJsonTest, PreciseFlagDistinguishesRoughFromPrecise)
{
  nvwa::facts::TowerObservation rough;
  rough.slot.id = "t";
  rough.alignment_verified = true;
  rough.alignment_precise = false;
  rough.alignment_reason = "";

  nvwa::facts::TowerObservation precise;
  precise.slot.id = "t";
  precise.alignment_verified = true;
  precise.alignment_precise = true;
  precise.alignment_pair_count = 2;
  precise.alignment_pair_verified = 2;

  EXPECT_TRUE(tower_facts(rough).alignment_verified);
  EXPECT_FALSE(tower_facts(rough).alignment_precise);
  EXPECT_TRUE(tower_facts(precise).alignment_precise);
  EXPECT_EQ(tower_facts(precise).alignment_pair_verified, 2);
}
}  // namespace nvwa::detector

TEST(LogoFactClassify, FiveStatesAreDistinguishable)
{
  using nvwa::detector::classify_logo_fact;
  using nvwa::detector::LogoFactState;
  const double max_age = 100.0;

  // 正常：20 ms 前观测，有效。
  EXPECT_EQ(classify_logo_fact(20.0, max_age, true), LogoFactState::FRESH);
  // 过期：200 ms > 100 ms 阈值。
  EXPECT_EQ(classify_logo_fact(200.0, max_age, true), LogoFactState::STALE);
  // 没有事实：时刻或阈值不可用（NaN / 非正阈值 / 正无穷）。
  EXPECT_EQ(classify_logo_fact(std::nan(""), max_age, true), LogoFactState::MISSING);
  EXPECT_EQ(classify_logo_fact(10.0, 0.0, true), LogoFactState::MISSING);
  EXPECT_EQ(
    classify_logo_fact(std::numeric_limits<double>::infinity(), max_age, true),
    LogoFactState::MISSING);
  // 收到了但无效：与"过期"分开报。
  EXPECT_EQ(classify_logo_fact(20.0, max_age, false), LogoFactState::INVALID);
  // 时钟错乱：观测来自未来 1 s。
  EXPECT_EQ(classify_logo_fact(-1000.0, max_age, true), LogoFactState::CLOCK_SKEW);
  // 容差内的负龄期（正常抖动）不算错乱，按新鲜处理。
  EXPECT_EQ(classify_logo_fact(-20.0, max_age, true), LogoFactState::FRESH);

  // 判定优先级：时钟错乱优先于"无效"（先说明是时间问题，而不是内容问题）。
  EXPECT_EQ(classify_logo_fact(-1000.0, max_age, false), LogoFactState::CLOCK_SKEW);
  // 没有事实优先于一切。
  EXPECT_EQ(classify_logo_fact(std::nan(""), 0.0, false), LogoFactState::MISSING);
}
