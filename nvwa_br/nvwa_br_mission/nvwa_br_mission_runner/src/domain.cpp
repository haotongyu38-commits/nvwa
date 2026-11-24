#include "nvwa_br_mission_runner/domain.hpp"

#include <algorithm>
#include <cctype>
#include <string>

#include "nvwa_facts/rules.hpp"

namespace nvwa::mission
{
// ---------------------------------------------------------------------------
// 枚举 -> 字符串
// ---------------------------------------------------------------------------
// 这些字符串会进日志、reason code 和测试断言。**不允许用枚举序号**做序列化：
// 中途重排枚举会让历史 rosbag 的语义错位，而"回放昨天的 bag 得到不同的结论"
// 是最难查的一类问题。

const char * to_string(Zone zone)
{
  switch (zone) {
    case Zone::START: return "START";
    case Zone::GROUND: return "GROUND";
    case Zone::STORAGE: return "STORAGE";
    case Zone::GROUND_PUBLIC_1: return "GROUND_PUBLIC_1";
    case Zone::STONE_BASE: return "STONE_BASE";
    case Zone::RAMP: return "RAMP";
    case Zone::TRANSFER: return "TRANSFER";
    case Zone::L1_PRIVATE: return "L1_PRIVATE";
    case Zone::L1_PUBLIC: return "L1_PUBLIC";
    case Zone::L2: return "L2";
    case Zone::CENTRAL_BASE: return "CENTRAL_BASE";
  }
  // 枚举被扩展但忘了加分支时，返回显式未知而不是默默返回某个合法名字。
  return "ZONE_UNKNOWN";
}

const char * to_string(ItemKind kind)
{
  switch (kind) {
    case ItemKind::BASE: return "BASE";
    case ItemKind::MIDDLE: return "MIDDLE";
    case ItemKind::TOP: return "TOP";
    case ItemKind::STONE: return "STONE";
  }
  return "ITEM_UNKNOWN";
}

const char * to_string(MissionPhase phase)
{
  switch (phase) {
    case MissionPhase::SETUP: return "SETUP";
    case MissionPhase::ACQUIRE: return "ACQUIRE";
    case MissionPhase::TRANSFER: return "TRANSFER";
    case MissionPhase::BUILD: return "BUILD";
    case MissionPhase::PROTECTION_QUALIFIED: return "PROTECTION_QUALIFIED";
    case MissionPhase::ACQUIRE_STONE: return "ACQUIRE_STONE";
    case MissionPhase::TRANSFER_STONE: return "TRANSFER_STONE";
    case MissionPhase::PLACE_STONE: return "PLACE_STONE";
    case MissionPhase::CONTINUE_BUILD: return "CONTINUE_BUILD";
    case MissionPhase::FINAL_SCORE: return "FINAL_SCORE";
    case MissionPhase::STOPPED: return "STOPPED";
  }
  return "PHASE_UNKNOWN";
}

const char * to_string(HealthState state)
{
  switch (state) {
    case HealthState::OK: return "OK";
    case HealthState::ESTOP: return "ESTOP";
    case HealthState::TIME_UP: return "TIME_UP";
    case HealthState::RECOVERING: return "RECOVERING";
  }
  return "HEALTH_UNKNOWN";
}

const char * to_string(Truth truth)
{
  switch (truth) {
    case Truth::TRUE: return "TRUE";
    case Truth::FALSE: return "FALSE";
    case Truth::UNKNOWN: return "UNKNOWN";
  }
  return "TRUTH_UNKNOWN";
}

const char * to_string(Team team)
{
  switch (team) {
    case Team::RED: return "RED";
    case Team::BLUE: return "BLUE";
  }
  return "TEAM_UNKNOWN";
}

const char * to_string(TopFace face)
{
  switch (face) {
    case TopFace::RED: return "RED_UP";
    case TopFace::BLUE: return "BLUE_UP";
    case TopFace::MIXED: return "MIXED_UP";
    case TopFace::UNKNOWN: return "FACE_UNKNOWN";
  }
  return "FACE_UNKNOWN";
}

const char * to_string(RobotRole role)
{
  switch (role) {
    case RobotRole::TR: return "TR";
    case RobotRole::BR: return "BR";
  }
  return "ROLE_UNKNOWN";
}

// ---------------------------------------------------------------------------
// 区域推导
// ---------------------------------------------------------------------------
namespace
{
std::string upper(const std::string & text)
{
  std::string out = text;
  std::transform(out.begin(), out.end(), out.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return out;
}

bool starts_with_ci(const std::string & text, const std::string & prefix)
{
  if (prefix.empty() || text.size() < prefix.size()) {
    return false;
  }
  return upper(text.substr(0, prefix.size())) == upper(prefix);
}
}  // namespace

std::optional<Team> team_from_string(const std::string & text)
{
  const std::string up = upper(text);
  if (up == "RED" || up == "R" || up == "红" || up == "红方") {
    return Team::RED;
  }
  if (up == "BLUE" || up == "B" || up == "蓝" || up == "蓝方") {
    return Team::BLUE;
  }
  return std::nullopt;
}

std::optional<Team> scoring_team(TopFace face)
{
  switch (face) {
    case TopFace::RED: return Team::RED;
    case TopFace::BLUE: return Team::BLUE;
    // 8.1.4：侧面上放两队都不得分；UNKNOWN 是没看清，同样不能给出归属。
    case TopFace::MIXED:
    case TopFace::UNKNOWN: return std::nullopt;
  }
  return std::nullopt;
}

std::optional<Zone> zone_from_slot(const std::string & slot_id, const std::string & level,
                                   bool is_public)
{
  if (slot_id.empty()) {
    return std::nullopt;
  }

  // 1) 明确的非塔位槽位。
  if (slot_id == "central_base") {
    return Zone::CENTRAL_BASE;
  }
  if (starts_with_ci(slot_id, "transfer")) {
    return Zone::TRANSFER;
  }
  if (starts_with_ci(slot_id, "stone_base")) {
    return Zone::STONE_BASE;
  }
  if (starts_with_ci(slot_id, "storage")) {
    return Zone::STORAGE;
  }
  if (starts_with_ci(slot_id, "ramp") || starts_with_ci(slot_id, "stair")) {
    return Zone::RAMP;
  }

  // 2) 塔位：由 level + public 决定。
  //    这一条**必须**用配置给的 level/public，不能从 id 字符串猜。
  //    猜错的后果是保护法则判错，而保护法则是取五色石的资格门槛（3.6.1），
  //    判错等于整场比赛的石头分（250）作废。
  const std::string level_up = upper(level);
  if (level_up == "L1") {
    return is_public ? Zone::L1_PUBLIC : Zone::L1_PRIVATE;
  }
  if (level_up == "L2") {
    // L2 的所有建塔处都算公共（3.6.1 的"公共建塔处"包含 L2 全部）。
    // 注意：即便配置写了 public=false 也归为 L2，因为规则按层判而不是按标记判。
    return Zone::L2;
  }
  if (level_up == "GROUND") {
    return is_public ? Zone::GROUND_PUBLIC_1 : Zone::GROUND;
  }

  // 3) 到此仍未识别：不猜。
  return std::nullopt;
}

// ---------------------------------------------------------------------------
// 层序
// ---------------------------------------------------------------------------
std::optional<ItemKind> expected_layer_kind(int layer_index)
{
  if (layer_index < 0 || layer_index >= static_cast<int>(LAYER_ORDER.size())) {
    return std::nullopt;
  }
  return LAYER_ORDER[static_cast<std::size_t>(layer_index)];
}

// ---------------------------------------------------------------------------
// 全塔判定
// ---------------------------------------------------------------------------
bool is_team_tower(const TowerSite & site, Team team)
{
  // 术语 22 / 3.5.7：结构完整（三层，层序由视觉保证）+ 顶面与本队同色。
  if (!site.structurally_complete || site.layers != TOWER_LAYERS) {
    return false;
  }
  // 3.5.6 / 8.1.4：侧面上放（半红半蓝）时两队都不得分 -> MIXED/UNKNOWN 都不是任何队的全塔。
  const auto owner = scoring_team(site.top_face);
  return owner.has_value() && *owner == team;
}

bool is_own_color_tower(const TowerSite & site, const TowerLayerTeams & teams, Team team)
{
  // 3.6.1 说明框：两座全塔必须用**本队**的塔基、中段和与本队同色顶面的塔顶搭建。
  // 这比 3.5.7 更严 —— 所以除了 is_team_tower 的三条，还要查塔基/中段的颜色归属。
  if (!is_team_tower(site, team)) {
    return false;
  }
  // 颜色未观测（nullopt）**不算**本队：把未知当成本队，等于在没看清的情况下
  // 宣布自己满足保护法则，进而去取 250 分的石头。宁缺勿错。
  if (!teams.foundation.has_value() || *teams.foundation != team) {
    return false;
  }
  if (!teams.middle.has_value() || *teams.middle != team) {
    return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// 机器人
// ---------------------------------------------------------------------------
int RobotView::max_items() const
{
  // 3.4.3 / 3.4.4
  return role == RobotRole::BR ? nvwa::facts::rules::ROBOT.br_max_items
                               : nvwa::facts::rules::ROBOT.tr_max_items;
}

// ---------------------------------------------------------------------------
// GuardDecision
// ---------------------------------------------------------------------------
GuardDecision GuardDecision::allow()
{
  return GuardDecision(true, std::string{}, std::string{});
}

GuardDecision GuardDecision::deny(std::string code, std::string detail)
{
  // 空原因码会让日志出现"失败了，原因是空"，比不记录更难查。
  if (code.empty()) {
    code = "UNSPECIFIED";
  }
  return GuardDecision(false, std::move(code), std::move(detail));
}
}  // namespace nvwa::mission
