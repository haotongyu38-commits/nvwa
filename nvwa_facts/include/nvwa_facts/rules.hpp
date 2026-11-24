// V3 规则常量表 —— 视觉系统唯一的规则来源。
// 设计原则
// --------
// 1. **只写规则，不写策略**。本模块回答"规则允许什么/要求什么"，不回答"我们先搭哪座塔"。
//    策略在行为树（nuwa_mission_decision）里，视觉包不得侵入。
// 2. **每一条常量都带条号**（格式 "术语 10" 或 "3.5.2"）。改规则时先改这里，再改算子。
// 3. **上游唯一**：`/data/workspace/V3.pdf`（第二十六届全国大学生机器人
//    大赛女娲补天竞技赛规则 **V3**，修订表版本行 `3  5/11/2026`）。**不要再用 V1/V2**。
//    V2->V3 的实质变更（逐条对照见 docs/audit/rules_v3_diff.md）：
//    * 五色石：直径约 200 mm / 400–440 g / 4 号足球 -> 直径 207~213 mm / 260–280 g / V300W 排球；
//    * 塔基/中段：重约 200–350 g -> 600 g±20%；
//    * 塔顶：重约 80–150 g -> 220 g±20%（附录 1 写 200 g±20%，两处**互相矛盾**，见 TODO）；
//    * 中央基座托座：深 100 mm -> 深度不小于 60 mm；
//    * 术语编号整体前移（原 2.4 删去）：塔基 11->10、中段 12->11、塔顶 13->12、
//      五色石 14->13、L1 15->14、坡道 16->15、L2 17->16、五色石基座 8->7；
//      从 传递区 18 起编号不变（V3 新增「失误 17」「围栏/隔板 21」抵消了前移）。
//
// 与旧版视觉方案（A 版）的四条关键差异（决定了本包的职责边界）
// ------------------------------------------------------------
// R1. **BR 不取货**。3.4.1 规定 TR 从储存区取塔基/中段、从地面第一公共区取塔顶；
//     3.4.5 规定交接只能发生在传递区；3.4.4 规定 BR 在地面区不得携带任何比赛用品。
//     因此 BR 的世界只有 传递区 -> 建塔处 -> 中央基座。储存区（storage）和 5x5 棋盘
//     （board）不在 BR 的视觉职责内，本包不再把它们建成槽位。
// R2. **塔顶开赛时"某一侧面向上"**（4.1.4）。术语 12 说明塔顶 4 个侧面半红半蓝、
//     2 个顶面一红一蓝。所以棋盘上不存在"红面朝上/蓝面朝上"的件；要拿到纯色顶面
//     必须**翻转**（3.5.8）。视觉的正确输出不是"这格是红顶/蓝顶"，而是
//     "这件当前哪个面朝上、翻哪一侧能得到目标色"。
// R3. **保护法则是五色石的前置资格，不是可选加分项**（3.6.1 + 术语 23）。先建成 >=2 座
//     全塔、其中 >=1 座在 L1 公共建塔处或 L2，才"有资格"取五色石并放中央基座。
// R4. **建塔顺序**（3.5.2）塔基 -> 中段 -> 塔顶；"塔基/中段与建塔处投影不超出 500x500"
//     （3.5.1）是视觉判据的直接来源。
#pragma once

#include <array>
#include <map>
#include <string>
#include <vector>

namespace nvwa::facts
{
namespace rules
{
// ---------------------------------------------------------------------------
// 条号常量：写进日志、事件 detail 与测试断言，便于赛后复盘逐条对照规则。
// ---------------------------------------------------------------------------
extern const std::map<std::string, std::string> CLAUSE;

// 规则快照版本。改任何常量都必须同步改这里、docs/audit/rules_v3_diff.md 与
// test/test_rules_v3_snapshot.cpp 的期望值，否则测试会红。
inline constexpr const char * RULEBOOK_VERSION = "V3";
inline constexpr const char * RULEBOOK_REVISION_DATE = "2026-11-05";

// ---------------------------------------------------------------------------
// 道具：三种比赛用品 + 五色石
// ---------------------------------------------------------------------------
struct BlockSpec {
  std::string name;
  std::array<double, 3> edge_m{{0.0, 0.0, 0.0}};
  std::array<double, 2> mass_g{{0.0, 0.0}};
  int count_total = 0;
  std::string side_face_pattern = "PURE";
  std::string clause;

  double max_edge_m() const;
};

extern const BlockSpec FOUNDATION; //塔基规格
extern const BlockSpec MIDDLE;     //中段规格
extern const BlockSpec TOP;      //塔顶规格   
// V3 术语 13：直径 207~213 mm，周径 650~670 mm，重 260~280 g（V300W 排球）。
// 单值取区间中位数用于几何推导；需要**区间**做证据判断时用下面的 RANGE，
// 不能把中位数当成实测上界或下界。
inline constexpr double STONE_DIAMETER_M = 0.210;
inline const std::array<double, 2> STONE_DIAMETER_RANGE_M{{0.207, 0.213}};
inline const std::array<double, 2> STONE_MASS_G{{260.0, 280.0}};

// ---------------------------------------------------------------------------
// 全塔：三层模板。视觉的 O_slot 完全按这里推导层间距，不再另写常数。
// ---------------------------------------------------------------------------
struct TowerSpec {
  std::array<double, 3> layer_heights_m{{0.350, 0.350, 0.200}};
  std::array<double, 3> layer_edges_m{{0.350, 0.350, 0.200}};

  double total_height_m() const;
  double center_z(int layer_index, double base_z_m = 0.0) const;
  std::array<double, 2> center_spacings_m() const;
};

extern const TowerSpec TOWER;

// ---------------------------------------------------------------------------
// 场地：视觉只用"到目标有多远""建塔处多大""基座多高多粗"，不做建图。
// ---------------------------------------------------------------------------
struct FieldSpec {
  double field_m = 11.0;
  double l1_size_m = 6.0;
  double l1_height_m = 0.600;
  double l1_fence_m = 0.050;
  double l2_size_m = 3.0;
  double l2_height_m = 0.900;
  double ramp_length_m = 3.500;
  double ramp_width_m = 1.000;
  double ramp_height_m = 0.600;
  double stair_tread_m = 0.300;
  double stair_rise_m = 0.150;
  int stair_count = 3;
  std::array<double, 2> transfer_zone_m{{1.000, 1.000}};
  double build_zone_edge_m = 0.500;
  double central_base_height_m = 0.800;
  double central_base_diameter_m = 0.270;
  double central_base_hole_diameter_m = 0.180;
  // V3 术语 20：托座「深度不小于 60 mm」——这是**下界**，不是典型值。
  double central_base_hole_depth_m = 0.060;
  double stone_base_height_m = 0.500;
  double stone_base_hole_depth_m = 0.060;
  // V3 术语 21：中央隔板厚 30 mm、高 50 mm；L1 防护栏厚 50 mm、内高 50 mm。
  double central_divider_thickness_m = 0.030;
  double central_divider_height_m = 0.050;
  double l1_fence_height_m = 0.050;

  // --- 派生量：视觉直接引用，避免在算子里出现魔法数 ---
  double l1_build_floor_z_m() const;
  double l2_build_floor_z_m() const;
  double tower_top_z_on_l2_m() const;
  double central_base_rim_z_m() const;
  double central_base_hole_radius_m() const;
  double central_base_rim_annulus_outer_radius_m() const;
};
extern const FieldSpec FIELD;

// ---------------------------------------------------------------------------
// 机器人能力与规则限制
// ---------------------------------------------------------------------------
struct RobotLimits {
  int br_max_items = 2;
  int tr_max_items = 3;
  double br_max_height_m = 1.200;
  double tr_max_height_m = 1.200;
  double two_robot_mass_kg = 60.0;
};

extern const RobotLimits ROBOT;

struct ProtectionSpec {
  int towers_required = 2;
  int public_required = 1;
  bool strict_own_color = true;
  bool permanent_once_qualified = true;
};

extern const ProtectionSpec PROTECTION;

// ---------------------------------------------------------------------------
// 塔顶朝向（4.1.4 + 术语 13）—— 这是 R2 的核心
// ---------------------------------------------------------------------------
struct TopOrientationRule {
  bool sides_mixed = true;
  bool opposite_faces_pure = true;
  std::string initial_face_up = "MIXED";
  bool flip_allowed = true;
  double flip_axis_deg = 90.0;
};

extern const TopOrientationRule TOP_ORIENTATION;

struct ScoringSpec {
  std::array<int, 3> layer_points_l1{{10, 20, 40}};
  std::array<int, 3> layer_points_l2{{20, 40, 80}};
  int stone_points = 250;
  int transfer_points = 5;
  bool top_scoring_by_face_color = true;
  bool no_score_if_order_wrong = true;
  bool no_score_if_in_contact_at_end = true;

  int tower_points(const std::string & level) const;
};

extern const ScoringSpec SCORING;

struct MatchSpec {
  double duration_s = 180.0;
  double setup_s = 60.0;
  double end_release_margin_s = 2.0;
};

extern const MatchSpec MATCH;

// ---------------------------------------------------------------------------
// 视觉侧不可越界的职责边界（语义常量，供 code review 与测试引用）
// ---------------------------------------------------------------------------
extern const std::vector<std::string> BR_OBSERVATION_REGIONS;

extern const std::map<std::string, std::string> BR_FORBIDDEN_REGIONS;
}  // namespace rules
}  // namespace nvwa::facts
