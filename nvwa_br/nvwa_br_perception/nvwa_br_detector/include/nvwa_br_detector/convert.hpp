// 事实 -> 消息字段的映射（**纯函数，不依赖 ROS**）。
//
// 为什么单独一层
// --------------
// 节点负责 ROS 收发，本层负责"我的枚举/事实结构 -> 消息字段值"。拆开的好处是：
// 映射可以在**没有 ROS 运行时**的机器上单测（枚举编码表、时间戳进位、JSON 形状），
// 而 ROS 侧只剩"给 msg 字段赋值"这种出错会立刻崩的代码。
//
// 编码约定（与 nvwa_interfaces/msg/*.msg 的注释严格一致，改这里等于改对外协议）
// ----------------------------------------------------------------------------
//   kind          0 UNKNOWN / 1 HEAVY_350（塔基或中段）/ 2 TOP_200（塔顶）
//   team/color    0 UNKNOWN / 1 RED / 2 BLUE
//   up_face       0 UNKNOWN / 1 PURE_RED / 2 PURE_BLUE / 3 MIXED（半红半蓝）
//   source_level  0 L0_ROI_3D / 1 L1_2D_DEPTH / 2 L2_SINGLE_3D / 3 L3_PRIOR
//   tower.state   0 UNKNOWN / 1 EMPTY / 2 FOUNDATION_PLACED / 3 STACK_READY
//                 4 COMPLETE / 5 WRONG_ORDER / 6 OCCUPIED_OR_INVALID / 7 LEANING
//
// MIXED 单独占一个码位（而不是并进 UNKNOWN）是有意的：它是**开赛时 12 个塔顶的
// 默认状态**（4.1.4），决策层必须区分"这件必须翻转"与"这件看不清"。合并成 0 就把
// "先翻转再封顶"这条唯一的得分路径丢掉了，表现为 8.1.4 白送分给对手。
//
// 同理 LEANING=7 而不是 6：塔状态码在**已发布的协议**里已经固定，
// 按枚举声明顺序"顺手"编码会让 LEANING 与 OCCUPIED_OR_INVALID 对调 —— 行为树会把
// "倾斜超限（继续叠会倒）"读成"塔位被占"，然后去换塔位，而塔其实已经搭到第三层。
#pragma once

#include <cmath>

#include <array>
#include <limits>
#include <cstdint>
#include <string>
#include <vector>

#include "nvwa_facts/contracts.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::detector
{
namespace common = nvwa::facts;

// ---------------------------------------------------------------------------
// 枚举编码表
// ---------------------------------------------------------------------------
inline constexpr std::array<std::uint8_t, 3> KIND_CODE{{0, 1, 2}};
inline constexpr std::array<std::uint8_t, 3> TEAM_CODE{{0, 1, 2}};
inline constexpr std::array<std::uint8_t, 4> UP_FACE_CODE{{0, 1, 2, 3}};

struct TowerStateCodeEntry {
  common::TowerState state;
  std::uint8_t code;
};

inline constexpr std::array<TowerStateCodeEntry, 8> TOWER_STATE_CODE{{
  {common::TowerState::UNKNOWN, 0},
  {common::TowerState::EMPTY, 1},
  {common::TowerState::FOUNDATION_PLACED, 2},
  {common::TowerState::STACK_READY, 3},
  {common::TowerState::COMPLETE, 4},
  {common::TowerState::WRONG_ORDER, 5},
  {common::TowerState::OCCUPIED_OR_INVALID, 6},
  {common::TowerState::LEANING, 7},
}};

std::uint8_t kind_code(common::PieceKind kind);
std::uint8_t team_code(common::TeamColor color);
std::uint8_t up_face_code(common::UpFace up_face);
std::uint8_t tower_state_code(common::TowerState state);
std::uint8_t source_level_code(common::SourceLevel level);

// ---------------------------------------------------------------------------
// 时间戳拆分
// ---------------------------------------------------------------------------
struct StampParts {
  std::int32_t sec = 0;
  std::uint32_t nanosec = 0;
};

StampParts stamp_to_parts(double stamp_s);

// ---------------------------------------------------------------------------
// 事实的扁平表示（对应 Python 的 *_to_dict）
// ---------------------------------------------------------------------------
struct PoseFacts {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
};

struct TopPoseFacts {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
};

struct DimensionsFacts {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct FlipFacts {
  bool needed = false;
  std::uint8_t target_color = 0;
  std::array<double, 3> axis{{0.0, 0.0, 0.0}};
  double angle_deg = 0.0;
  bool flip_required = false;
  bool flip_plan_valid = false;
  bool orientation_observable = false;
};

struct PieceFacts {
  std::string slot_id;
  std::string track_id;
  std::uint8_t kind = 0;
  std::uint8_t color = 0;
  std::uint8_t up_face = 0;
  std::uint8_t source_level = 3;
  double confidence = 0.0;
  bool graspable = false;
  int stack_index = 0;
  PoseFacts pose;
  TopPoseFacts top_pose;
  DimensionsFacts dimensions;
  FlipFacts flip;
  double stamp_s = 0.0;
  std::string frame_id = "base_link";
  std::array<int, 4> image_bbox{{0, 0, 0, 0}};
  bool image_bbox_valid = false;
};

struct TowerFacts {
  std::string slot_id;
  std::string level;
  bool is_public_build_zone = false;
  std::uint8_t state = 0;
  double height_m = 0.0;
  double top_edge_m = 0.0;
  double footprint_m = 0.0;
  double verticality_deg = 0.0;
  bool verticality_valid = false;
  std::uint8_t top_face = 0;
  std::uint8_t scoring_team = 0;
  std::vector<std::string> layers;
  double confidence = 0.0;
  std::uint8_t source_level = 3;
  double stamp_s = 0.0;
  bool structurally_complete = false;
  bool alignment_verified = false;
  int alignment_pair_count = 0;
  int alignment_pair_verified = 0;
  bool alignment_precise = false;
  bool alignment_requires_edges = true;
  std::string alignment_reason;
  std::uint8_t foundation_team = 0;
  std::uint8_t middle_team = 0;
  std::uint8_t top_face_team = 0;
};

struct SlotFacts {
  std::string group;
  std::string slot_id;
  std::string state;
  double confidence = 0.0;
  double observed_at_s = 0.0;
  std::uint8_t source_level = 3;
  double ttl_s = 0.0;
  std::string detail;
};

enum class LogoFactState : std::uint8_t {
  FRESH = 0,
  STALE = 1,
  MISSING = 2,
  INVALID = 3,
  CLOCK_SKEW = 4,
};

inline const char * logo_fact_state_name(LogoFactState state)
{
  switch (state) {
    case LogoFactState::FRESH:
      return "FRESH";
    case LogoFactState::STALE:
      return "STALE";
    case LogoFactState::MISSING:
      return "MISSING";
    case LogoFactState::INVALID:
      return "INVALID";
    case LogoFactState::CLOCK_SKEW:
      return "CLOCK_SKEW";
  }
  return "UNKNOWN";
}

constexpr double kLogoClockSkewToleranceMs = 500.0;

inline LogoFactState classify_logo_fact(
  double age_ms, double max_age_ms, bool valid)
{
  // 时刻或阈值不可用：连"有多旧"都说不出来 = 没有可用事实。
  if (!std::isfinite(age_ms) || !std::isfinite(max_age_ms) || max_age_ms <= 0.0) {
    return LogoFactState::MISSING;
  }
  // 观测在"未来"且超出容差：时钟跳变/跨时钟域/回放，不能当"刚刚观测"。
  if (age_ms < -kLogoClockSkewToleranceMs) {
    return LogoFactState::CLOCK_SKEW;
  }
  // 收到了但内容无效：与"过期"分开报。
  if (!valid) {
    return LogoFactState::INVALID;
  }
  if (age_ms > max_age_ms) {
    return LogoFactState::STALE;
  }
  return LogoFactState::FRESH;
}

struct EventFacts {
  std::string code;
  std::string source_id;
  double confidence = 0.0;
  std::string detail;
  double stamp_s = 0.0;
};

struct CuboidEdgeFacts {
  std::array<double, 3> start{{0.0, 0.0, 0.0}};
  std::array<double, 3> end{{0.0, 0.0, 0.0}};
  double length_m = 0.0;
  bool observable = false;
  double confidence = 0.0;
  int edge_index = -1;
  std::string cuboid_id;
  int direction_axis = -1;
  int side_sign = 0;
  double obb_residual_m = 0.0;
  std::string reason;
};

struct CuboidFacts {
  std::string track_id;
  std::string slot_id;
  std::uint8_t kind = 0;
  std::uint8_t team_color = 0;
  PoseFacts pose;
  DimensionsFacts dimensions;
  std::array<double, 6> pose_covariance{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  int visible_edge_count = 0;
  std::vector<std::string> visible_faces;
  double measured_edge_long_m = 0.0;
  double measured_edge_short_m = 0.0;
  double top_visible_ratio = 0.0;
  int center_constraints = 0;
  std::vector<CuboidEdgeFacts> edges_3d;
  double confidence = 0.0;
  bool valid = false;
  std::string reason;
  double stamp_s = 0.0;
};

struct EdgePairFacts {
  int lower_edge_index = -1;
  int upper_edge_index = -1;
  int direction_axis = -1;
  double distance_m = 0.0;
  double angle_deg = 0.0;
  double offset_x_m = 0.0;
  double offset_y_m = 0.0;
  double endpoint_gap_m = 0.0;
  bool observable = false;
};

struct LayerAlignmentFacts {
  std::string tower_slot;
  std::string lower_id;
  std::string upper_id;
  double dx_m = 0.0;
  double dy_m = 0.0;
  double delta_yaw_rad = 0.0;
  double tilt_deg = 0.0;
  double support_overlap_ratio = 0.0;
  double max_extent_m = 0.0;
  bool valid = false;
  double confidence = 0.0;
  std::string reason;
  double stamp_s = 0.0;
  std::vector<EdgePairFacts> edge_pairs;
  int edge_match_count = 0;
  double edge_max_error_m = 0.0;
  double edge_angle_error_deg = 0.0;
  bool edge_alignment_valid = false;
  bool edge_evidence_conflict = false;
  double correction_x_m = 0.0;
  double correction_y_m = 0.0;
  double center_uncertainty_m = std::numeric_limits<double>::quiet_NaN();
};

struct TopOrientationFacts {
  std::string slot_id;
  std::uint8_t up_face = 0;
  std::array<double, 3> red_direction{{0.0, 0.0, 0.0}};
  std::array<double, 3> red_normal{{0.0, 0.0, 0.0}};
  std::array<double, 3> blue_normal{{0.0, 0.0, 0.0}};
  bool orientation_valid = false;
  bool flip_plan_valid = false;
  std::array<double, 3> flip_axis{{0.0, 0.0, 0.0}};
  double flip_angle_deg = 0.0;
  double confidence = 0.0;
  std::string reason;
  double stamp_s = 0.0;
};

struct TowerAffiliationFacts {
  std::string slot_id;
  std::uint8_t foundation_team = 0;
  std::uint8_t middle_team = 0;
  std::uint8_t top_face_team = 0;
  std::uint8_t scoring_team = 0;
  bool is_opponent_base = false;
  bool is_opponent_scoring = false;
  bool valid = false;
  double confidence = 0.0;
  std::string reason;
  double stamp_s = 0.0;
};

PieceFacts piece_facts(const common::PieceObservation & item);
TowerFacts tower_facts(const common::TowerObservation & item);
SlotFacts slot_facts(const common::SlotRecord & record);
EventFacts event_facts(const common::VisionEvent & event);
CuboidFacts cuboid_facts(const common::ObservedCuboid & item);
CuboidEdgeFacts cuboid_edge_facts(const common::CuboidEdge3D & item);
LayerAlignmentFacts layer_alignment_facts(const common::LayerAlignment & item);
TopOrientationFacts top_orientation_facts(const common::TopOrientation & item);
TowerAffiliationFacts tower_affiliation_facts(const common::TowerAffiliation & item);

// ---------------------------------------------------------------------------
// JSON 旁路（publish_json:=true 时才用）
// ---------------------------------------------------------------------------
std::string json_number(double value);

std::string json_string(const std::string & value);

std::string blocks_json(double stamp_s, const std::string & frame_id, const std::vector<PieceFacts> & items);
std::string towers_json(double stamp_s, const std::vector<TowerFacts> & items);
std::string world_state_json(double stamp_s, const std::vector<SlotFacts> & items);
std::string events_json(double stamp_s, const std::vector<EventFacts> & items);
std::string cuboids_json(double stamp_s, const std::vector<CuboidFacts> & items);
std::string layer_alignments_json(double stamp_s, const std::vector<LayerAlignmentFacts> & items);
std::string top_orientations_json(double stamp_s, const std::vector<TopOrientationFacts> & items);
std::string tower_affiliations_json(double stamp_s, const std::vector<TowerAffiliationFacts> & items);
}  // namespace nvwa::detector
