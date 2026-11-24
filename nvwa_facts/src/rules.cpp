#include "nvwa_facts/rules.hpp"

#include <algorithm>
#include <limits>
#include <numeric>

namespace nvwa::facts
{
namespace rules
{
const std::map<std::string, std::string> CLAUSE = {
  {"match_duration", "3.1.2 / 3.7.1"},
  {"setup_duration", "4.1.1"},
  {"foundation", "术语 10"},
  {"middle", "术语 11"},
  {"top", "术语 12"},
  {"stone", "术语 13"},
  {"l1", "术语 14"},
  {"ramp_stairs", "术语 15"},
  {"l2", "术语 16"},
  {"transfer_zone", "术语 18"},
  {"build_zone", "术语 19"},
  {"central_base", "术语 20"},
  {"stone_base", "术语 7"},
  {"whole_tower", "术语 22"},
  {"protection", "术语 23 / 3.6.1"},
  {"tr_pickup", "3.4.1"},
  {"tr_deliver", "3.4.2"},
  {"tr_capacity", "3.4.3"},
  {"br_capacity", "3.4.4"},
  {"handover", "3.4.5"},
  {"br_zones", "3.2.2"},
  {"tower_order", "3.5.2"},
  {"tower_footprint", "3.5.1"},
  {"no_drag", "3.5.3"},
  {"l2_top_requires_br_in_l2", "3.5.4"},
  {"top_scoring_by_face", "3.5.6 / 8.1.4"},
  {"top_flip_allowed", "3.5.8"},
  {"stone_flow", "3.6.3 / 3.6.5"},
  {"top_initial_pose", "4.1.4"},
  {"scoring_l1", "8.1.3"},
  {"scoring_l2", "8.1.3"},
  {"scoring_stone", "8.1.5"},
  {"no_score_on_contact", "8.1.6a"},
  {"no_score_wrong_order", "8.1.6b"},
};

double BlockSpec::max_edge_m() const
{
  return std::max(edge_m[0], std::max(edge_m[1], edge_m[2]));
}

// 重量取 V3 的「±20%」区间：600 g±20% -> 480~720 g；220 g±20% -> 176~264 g。
// 注意 V3 附录 1 对塔顶写的是「重约 200 g±20%」（-> 160~240 g），与术语 12 的
// 220 g±20% 矛盾。这里采用**正文术语**的值，并在 rules_v3_diff.md 里登记冲突；
// 澄清前不要把重量当成可以区分品类的判据。
const BlockSpec FOUNDATION{
  "FOUNDATION", {{0.350, 0.350, 0.350}}, {{480.0, 720.0}}, 20, "PURE", "术语 10"};
const BlockSpec MIDDLE{
  "MIDDLE", {{0.350, 0.350, 0.350}}, {{480.0, 720.0}}, 20, "PURE", "术语 11"};
const BlockSpec TOP{
  "TOP", {{0.200, 0.200, 0.200}}, {{176.0, 264.0}}, 12, "MIXED", "术语 12"};

double TowerSpec::total_height_m() const
{
  return layer_heights_m[0] + layer_heights_m[1] + layer_heights_m[2];
}

double TowerSpec::center_z(int layer_index, double base_z_m) const
{
  if (layer_index < 0 || layer_index >= static_cast<int>(layer_heights_m.size())) {
    // 越界层号没有任何合法解释：返回 NaN 让调用方的残差比较失败，
    // 而不是悄悄返回一个看起来正常的高度。
    return std::numeric_limits<double>::quiet_NaN();
  }
  double bottom = base_z_m;
  for (int index = 0; index < layer_index; ++index) {
    bottom += layer_heights_m[static_cast<std::size_t>(index)];
  }
  return bottom + layer_heights_m[static_cast<std::size_t>(layer_index)] / 2.0;
}

std::array<double, 2> TowerSpec::center_spacings_m() const
{
  return {{
    (layer_heights_m[0] + layer_heights_m[1]) / 2.0,
    (layer_heights_m[1] + layer_heights_m[2]) / 2.0,
  }};
}

const TowerSpec TOWER{};

double FieldSpec::l1_build_floor_z_m() const
{
  return l1_height_m;
}

double FieldSpec::l2_build_floor_z_m() const
{
  return l2_height_m;
}

double FieldSpec::tower_top_z_on_l2_m() const
{
  return l2_height_m + TOWER.total_height_m();
}

double FieldSpec::central_base_rim_z_m() const
{
  return l2_height_m + central_base_height_m;
}

double FieldSpec::central_base_hole_radius_m() const
{
  return central_base_hole_diameter_m / 2.0;
}

double FieldSpec::central_base_rim_annulus_outer_radius_m() const
{
  return central_base_diameter_m / 2.0;
}

const FieldSpec FIELD{};

const RobotLimits ROBOT{};

const ProtectionSpec PROTECTION{};

const TopOrientationRule TOP_ORIENTATION{};

int ScoringSpec::tower_points(const std::string & level) const
{
  // 只有 "L2" 走 L2 分值表；大小写不敏感，其余任何输入按 L1 处理。
  // 这样"拼错 L2"不会静默拿到 L1 的分值表而把节拍账算错一半以上。
  std::string upper = level;
  for (char & character : upper) {
    if (character >= 'a' && character <= 'z') {
      character = static_cast<char>(character - 'a' + 'A');
    }
  }
  const std::array<int, 3> & table = (upper == "L2") ? layer_points_l2 : layer_points_l1;
  return std::accumulate(table.begin(), table.end(), 0);
}

const ScoringSpec SCORING{};

const MatchSpec MATCH{};

const std::vector<std::string> BR_OBSERVATION_REGIONS = {
  "transfer", "L1_build", "L2_build", "central_base"};

const std::map<std::string, std::string> BR_FORBIDDEN_REGIONS = {
  {"storage", "3.4.1：塔基/中段由 TR 从储存区取；3.4.4：BR 在地面区不得携带"},
  {"ground_board_5x5", "3.4.1：塔顶由 TR 从地面第一公共区取；4.1.4：初始侧面向上"},
  {"stone_base", "3.6.3：五色石由 TR 从石基座取下，再在传递区交给 BR"},
};
}  // namespace rules
}  // namespace nvwa::facts
