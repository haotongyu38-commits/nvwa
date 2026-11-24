// 视觉事实的数据原语：几何量、枚举、观测结构与快照。
//
// 命名与职责约定
// --------------
// * 这里的类型**只描述"世界看起来是什么"**，不含任何动作/任务语义。凡是 PICK、PLACE、
//   S_xxx 之类的意图词一律不允许出现在本层（行为树的职责）。
// * 所有几何量单位统一为**米 / 弧度 / 秒**；对外 JSON 时再转角度与毫米。
// * 坐标系一律显式写在类型里（Pose3::frame_id）。默认值是 "camera_link"，
//   **任何进入世界状态表的事实都必须已经变到 base_link**，由 pipeline 负责，算子不做变换。
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <limits>
#include <string>
#include <vector>

#include "nvwa_facts/contracts.hpp"

namespace nvwa::facts
{
using Matrix3 = std::array<std::array<double, 3>, 3>;
using Matrix4 = std::array<std::array<double, 4>, 4>;

// ---------------------------------------------------------------------------
// 基础几何
// ---------------------------------------------------------------------------
struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;

  Vec3() = default;
  Vec3(double x_in, double y_in, double z_in);

  Vec3 operator+(const Vec3 & other) const;
  Vec3 operator-(const Vec3 & other) const;
  Vec3 operator*(double factor) const;
  friend Vec3 operator*(double factor, const Vec3 & vector);

  Vec3 scale(double factor) const;
  double dot(const Vec3 & other) const;
  Vec3 cross(const Vec3 & other) const;
  double norm() const;
  Vec3 normalized() const;
  Vec3 horizontal() const;
  double angle_to_deg(const Vec3 & other) const;
  std::array<double, 3> as_array() const;
  double operator[](std::size_t index) const;
};

inline const Vec3 Z_AXIS{0.0, 0.0, 1.0};

struct Pose3 {
  Vec3 position;
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  std::string frame_id = "camera_link";

  Pose3() = default;
  Pose3(
    const Vec3 & position_in, double roll_in = 0.0, double pitch_in = 0.0, double yaw_in = 0.0,
    const std::string & frame_in = "camera_link");

  Pose3 translated(const Vec3 & offset) const;
};

double normalize_yaw_quarter_turn(double yaw);

struct Dimensions {
  double length = 0.0;
  double width = 0.0;
  double height = 0.0;

  std::array<double, 3> sorted() const;
  double max() const;
};

struct CameraIntrinsics {
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  int width = 0;
  int height = 0;

  std::optional<std::array<double, 2>> pixel_of(const Vec3 & point) const;
  double mm_per_pixel(double distance_m) const;
};

struct ImageFrame {
  int width = 0;
  int height = 0;
  std::vector<std::uint8_t> rgb;
  double stamp_s = 0.0;
  std::string frame_id = "camera_link";

  void validate() const;
  std::array<std::uint8_t, 3> pixel(int x, int y) const;
  std::vector<std::array<std::uint8_t, 3>> pixel_region(
    const std::array<int, 4> & bbox, double inset = 0.0) const;
};

// ---------------------------------------------------------------------------
// 枚举：颜色 / 件的类别 / 面朝向 / 塔状态 / 事件
//
// 全部用 enum class。凡是 Python 侧 IntEnum 的（TeamColor / PieceKind / SourceLevel），
// 数值必须与之逐一相同：它们会被写进消息字段，消费者按整数比较，
// 一旦数值漂移，跨语言两侧看到的就是两个不同的世界。
// ---------------------------------------------------------------------------
enum class TeamColor : int {
  UNKNOWN = 0,
  RED = 1,
  BLUE = 2,
};

std::string to_string(TeamColor color);
TeamColor opponent(TeamColor color);

enum class PieceKind : int {
  UNKNOWN = 0,
  HEAVY_350 = 1,
  TOP_200 = 2,
};

std::string to_string(PieceKind kind);

enum class LayerRole {
  FOUNDATION,
  MIDDLE,
  TOP,
};

std::string to_string(LayerRole role);

enum class UpFace {
  UNKNOWN,
  PURE_RED,
  PURE_BLUE,
  MIXED,
};

std::string to_string(UpFace face);
TeamColor up_face_color(UpFace face);
bool usable_for_scoring(UpFace face);

enum class TowerState {
  UNKNOWN,
  EMPTY,
  FOUNDATION_PLACED,
  STACK_READY,
  COMPLETE,
  WRONG_ORDER,
  LEANING,
  OCCUPIED_OR_INVALID,
};

std::string to_string(TowerState state);

enum class SlotGroup {
  TRANSFER,
  TOWER,
  PEDESTAL,
  ROBOT_POSE,
};

std::string to_string(SlotGroup group);

enum class EventCode {
  LAYER_OK,
  TOWER_OK,
  TOWER_WRONG_ORDER,
  TOWER_LEANING,
  SLOT_OCCUPIED,
  TOP_NEEDS_FLIP,
  TOP_FACE_MISMATCH,
  NO_TOP_AVAILABLE,
  NO_PIECE_IN_TRANSFER,
  LOW_CONFIDENCE,
  PREDICTION_MISMATCH,
  STONE_SEATED,
  POST_OBSERVATION_MISSING,
  POST_OBSERVATION_STALE,
  CLOCK_SKEW,
};

std::string to_string(EventCode code);

struct VisionEvent {
  EventCode code = EventCode::LOW_CONFIDENCE;
  double stamp_s = 0.0;
  std::string source_id;
  double confidence = 0.0;
  std::string detail;

  std::string to_json() const;
};

// ---------------------------------------------------------------------------
// 聚合类型
// ---------------------------------------------------------------------------
struct TowerSlot {
  std::string id;
  std::string level;
  bool is_public = false;
  Vec3 center_map;
  double floor_z_m = 0.0;

  bool is_public_build_zone() const;
};

struct FlipPlan {
  bool needed = false;
  Vec3 axis;
  double angle_deg = 0.0;
  TeamColor target_color = TeamColor::UNKNOWN;
  UpFace current_up = UpFace::UNKNOWN;
  Vec3 source_face_normal;

  // --- 三值语义（P0 修正）：三者独立，禁止再靠一个 needed 表达 ---
  bool flip_required = false;
  bool flip_plan_valid = false;
  bool orientation_observable = false;
};

struct FaceObservation {
  std::string name;
  Vec3 normal;
  Vec3 centroid;
  int point_count = 0;
  double plane_rms_m = 0.0;
  UpFace up_face = UpFace::UNKNOWN;
  double color_confidence = 0.0;

  bool is_horizontal() const;
};

// ---------------------------------------------------------------------------
// 单层方块的棱线 / 位姿（M2）
// ---------------------------------------------------------------------------
struct CuboidEdge3D {
  Vec3 start;
  Vec3 end;
  double length_m = 0.0;
  bool observable = false;
  double confidence = 0.0;
  std::string reason;

  // --- M9：棱线身份（没有身份就无法做"上下层对应棱线"比较） ---
  int edge_index = -1;
  std::string cuboid_id;
  int direction_axis = -1;
  int side_sign = 0;
  double obb_residual_m = 0.0;
};

struct ObservedCuboid {
  std::string track_id;
  PieceKind kind = PieceKind::UNKNOWN;
  TeamColor team_color = TeamColor::UNKNOWN;
  Pose3 pose;
  Dimensions dimensions;
  Vec3 top_normal = Z_AXIS;
  std::array<double, 6> pose_covariance{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  std::vector<CuboidEdge3D> edges_3d;
  int visible_edge_count = 0;
  std::vector<std::string> visible_faces;
  double measured_edge_long_m = 0.0;
  double measured_edge_short_m = 0.0;
  double top_visible_ratio = 0.0;
  int center_constraints = 0;
  std::string tower_slot;
  int layer_index = -1;
  std::string frame_id = "base_link";
  double stamp_s = 0.0;
  double confidence = 0.0;
  bool valid = false;
  std::string reason;
};

// ---------------------------------------------------------------------------
// 层间对齐（M3 + M9）
// ---------------------------------------------------------------------------
struct EdgePairError {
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

struct LayerAlignment {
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
  std::string frame_id = "base_link";
  double stamp_s = 0.0;

  // --- M9：对应棱线 ---
  std::vector<EdgePairError> edge_pairs;
  int edge_match_count = 0;
  double edge_max_error_m = 0.0;
  double edge_angle_error_deg = 0.0;
  bool edge_alignment_valid = false;
  bool edge_evidence_conflict = false;
  double correction_x_m = 0.0;
  double correction_y_m = 0.0;
  double center_uncertainty_m = std::numeric_limits<double>::quiet_NaN();
};

// ---------------------------------------------------------------------------
// 整塔层间对齐快照（S0）
// ---------------------------------------------------------------------------
struct LayerPairAlignment {
  int lower_layer = -1;
  int upper_layer = -1;
  bool observable = false;
  LayerAlignment alignment;
};

struct TowerAlignmentSnapshot {
  std::string tower_slot;
  std::string frame_id = "base_link";
  double stamp_s = 0.0;
  std::uint64_t generation = 0;
  std::vector<LayerPairAlignment> pairs;
  int required_pairs = 0;
  int observed_pairs = 0;
  int verified_pairs = 0;
  bool complete = false;
  bool verified = false;
  std::string reason;
};

// ---------------------------------------------------------------------------
// 塔顶混色方向（M4）
// ---------------------------------------------------------------------------
struct TopOrientation {
  std::string slot_id;
  UpFace up_face = UpFace::UNKNOWN;
  Vec3 mixed_face_red_direction_3d;
  Vec3 red_pure_normal;
  Vec3 blue_pure_normal;
  bool orientation_valid = false;
  bool flip_plan_valid = false;
  Vec3 flip_axis;
  double flip_angle_deg = 0.0;
  double confidence = 0.0;
  std::string reason;
  std::string frame_id = "base_link";
  double stamp_s = 0.0;
};

struct PieceObservation {
  std::string id;
  PieceKind kind = PieceKind::UNKNOWN;
  TeamColor color = TeamColor::UNKNOWN;
  UpFace up_face = UpFace::UNKNOWN;
  Pose3 pose;
  Pose3 top_pose;
  Dimensions dimensions;
  double confidence = 0.0;
  int point_count = 0;
  SourceLevel source_level = SourceLevel::L3_PRIOR;
  double stamp_s = 0.0;
  std::string slot_group = "transfer";
  std::string track_id;
  std::optional<std::array<int, 4>> image_bbox;
  int stack_index = 0;
  std::optional<FlipPlan> flip;
  double residual = 0.0;

  bool graspable() const;
};

struct TowerObservation {
  TowerSlot slot;
  TowerState state = TowerState::UNKNOWN;
  double height_m = 0.0;
  double top_edge_m = 0.0;
  double footprint_m = 0.0;
  double verticality_deg = 0.0;
  bool verticality_valid = false;
  UpFace top_face = UpFace::UNKNOWN;
  std::vector<std::string> layers;
  std::vector<Vec3> layer_centers;
  double confidence = 0.0;
  SourceLevel source_level = SourceLevel::L3_PRIOR;
  double stamp_s = 0.0;
  double residual = 0.0;

  // --- 分事实观测时刻（P0-1）---
  double structure_observed_at_s = 0.0;
  double alignment_observed_at_s = 0.0;
  double top_observed_at_s = 0.0;

  // --- 结构完整与几何合格分离（P0 修正） ---
  bool structurally_complete = false;
  bool alignment_verified = false;
  std::string alignment_reason;

  // --- S0：精确层间对齐的聚合结果（追加字段，语义见 TowerAlignmentSnapshot） ---
  int alignment_pair_count = 0;
  int alignment_pair_verified = 0;
  bool alignment_precise = false;
  bool alignment_requires_edges = true;

  // --- 敌我塔：逐层颜色与得分归属分离（M5） ---
  TeamColor foundation_team = TeamColor::UNKNOWN;
  TeamColor middle_team = TeamColor::UNKNOWN;
  TeamColor top_face_team = TeamColor::UNKNOWN;

  TeamColor is_whole_tower_of() const;
};

// ---------------------------------------------------------------------------
// 敌我塔归属（M5）
// ---------------------------------------------------------------------------
struct TowerAffiliation {
  std::string slot_id;
  TeamColor foundation_team = TeamColor::UNKNOWN;
  TeamColor middle_team = TeamColor::UNKNOWN;
  TeamColor top_face_team = TeamColor::UNKNOWN;
  TeamColor scoring_team = TeamColor::UNKNOWN;
  bool is_opponent_base = false;
  bool is_opponent_scoring = false;
  bool valid = false;
  double confidence = 0.0;
  std::string reason;
  std::string frame_id = "base_link";
  double stamp_s = 0.0;
};

struct SlotRecord {
  std::string group;
  std::string slot_id;
  std::string state;
  double confidence = 0.0;
  double stamp_s = 0.0;
  SourceLevel source_level = SourceLevel::L3_PRIOR;
  double ttl_s = 0.0;
  std::string detail;

  double age_s() const;

  TruthValue freshness(double now_s) const;
  bool expired(double now_s) const;
  SlotRecord at(double now_s) const;

  std::string to_json() const;
};

struct PerceptionSnapshot {
  double stamp_s = 0.0;
  std::vector<PieceObservation> pieces;
  std::vector<TowerObservation> towers;
  std::vector<VisionEvent> events;
  std::vector<SlotRecord> world;
  std::vector<std::string> diagnostics;

  const PieceObservation * piece(const std::string & piece_id) const;
  const TowerObservation * tower(const std::string & slot_id) const;
  std::vector<const PieceObservation *> graspable() const;
};
}  // namespace nvwa::facts
