#include "nvwa_br_mission_runner/guards.hpp"

#include <cmath>
#include <limits>
#include <set>
#include <string>

#include "nvwa_facts/rules.hpp"

namespace nvwa::mission
{
namespace rules = nvwa::facts::rules;

namespace
{
constexpr double kEps = 1e-9;

std::string clause(const char * key)
{
  const auto it = rules::CLAUSE.find(key);
  return it == rules::CLAUSE.end() ? std::string("?") : it->second;
}

std::string with_clause(std::string detail, const char * key)
{
  detail += "（";
  detail += clause(key);
  detail += "）";
  return detail;
}
}  // namespace

// ---------------------------------------------------------------------------
// ProtectionLatch
// ---------------------------------------------------------------------------
void ProtectionLatch::reset()
{
  qualified_ = false;
  current_recheck_ = false;
  team_towers_ = 0;
  public_towers_ = 0;
}

bool ProtectionLatch::update(const std::vector<TowerSite> & sites,
                             const std::vector<TowerLayerTeams> & teams, Team team,
                             bool strict_own_color)
{
  // 3.6.2：一旦满足即永久满足。已闩锁时直接返回，**不重算** ——
  // 重算会把"对手翻了我的塔顶"变成"资格没了"，而规则说的是资格不该没。
  if (qualified_) {
    current_recheck_ = false;
    return true;
  }

  // sites 与 teams 必须一一对应。不匹配时**不做判定**（返回 false），
  // 而不是跳过缺失项继续数 —— 跳过会让"少给了颜色归属"静默变成"这座塔不算"，
  // 于是保护法则永远不满足，而原因看起来是"塔没搭好"。
  if (sites.size() != teams.size()) {
    current_recheck_ = false;
    team_towers_ = 0;
    public_towers_ = 0;
    return false;
  }

  int team_count = 0;
  int public_count = 0;
  for (std::size_t i = 0; i < sites.size(); ++i) {
    const TowerSite & site = sites[i];
    const bool is_mine = strict_own_color ? is_own_color_tower(site, teams[i], team)
                                         : is_team_tower(site, team);
    if (!is_mine) {
      continue;
    }
    ++team_count;
    // 3.6.1：至少一座在**公共**建塔处（L1 公共区或 L2）。
    // 判据来自配置推出的 Zone，不从槽位名字字符串猜。
    if (site.is_public || site.zone == Zone::L1_PUBLIC || site.zone == Zone::L2) {
      ++public_count;
    }
  }

  team_towers_ = team_count;
  public_towers_ = public_count;
  current_recheck_ = true;
  qualified_ = team_count >= rules::PROTECTION.towers_required &&
               public_count >= rules::PROTECTION.public_required;
  return qualified_;
}

// ---------------------------------------------------------------------------
// RuleGuard
// ---------------------------------------------------------------------------
RuleGuard::RuleGuard(Team team) : team_(team), strict_own_color_(rules::PROTECTION.strict_own_color)
{
}

// ---------------------------------------------------------------- 区域
GuardDecision RuleGuard::check_zone(RobotRole role, Zone zone, int carried) const
{
  if (role == RobotRole::TR) {
    // 3.2.1 / 4.3.1：TR 严禁进入 L1 区与 L2 区的任何地方。
    if (zone == Zone::L1_PRIVATE || zone == Zone::L1_PUBLIC || zone == Zone::L2) {
      return GuardDecision::deny(
        "TR_ZONE_FORBIDDEN",
        with_clause("TR 不得进入 L1/L2 任何区域（当前在 " + std::string(to_string(zone)) + "）",
                    "br_zones"));
    }
    return GuardDecision::allow();
  }

  // BR：3.2.2 允许在地面区运行，但 3.4.4 规定**不得携带用品**。
  if (carried > 0 &&
      (zone == Zone::START || zone == Zone::GROUND || zone == Zone::STORAGE ||
       zone == Zone::GROUND_PUBLIC_1 || zone == Zone::STONE_BASE)) {
    return GuardDecision::deny(
      "BR_CARRY_IN_GROUND",
      with_clause("BR 在地面区不得携带任何比赛用品（当前携带 " + std::to_string(carried) + " 件）",
                  "br_capacity"));
  }
  return GuardDecision::allow();
}

// ---------------------------------------------------------------- 携带
GuardDecision RuleGuard::check_carry(RobotRole role, int carried,
                                    std::optional<ItemKind> kind) const
{
  if (carried < 0) {
    // 负数是上游算错了（观测解析 bug）。不能当成 0 放行。
    return GuardDecision::deny("CARRY_COUNT_INVALID", "携带件数为负数，观测数据不可信");
  }

  const int limit = role == RobotRole::BR ? rules::ROBOT.br_max_items : rules::ROBOT.tr_max_items;
  if (carried > limit) {
    return GuardDecision::deny(
      "CARRY_LIMIT_EXCEEDED", with_clause(std::string(to_string(role)) + " 携带 " +
                                            std::to_string(carried) + " 件超过上限 " +
                                            std::to_string(limit),
                                          role == RobotRole::BR ? "br_capacity" : "tr_capacity"));
  }

  // 五色石不能与其它用品混装：术语 20 的石是单独一件，混装既不合规也会压坏件。
  // carried>=1 且 kind==STONE 说明"手里有石"，此时若还带着别的件，调用方没法表达
  // （本接口只有一个 kind 参数）—— 所以这里只在 carried>1 且 kind==STONE 时拒绝。
  if (kind.has_value() && *kind == ItemKind::STONE && carried > 1) {
    return GuardDecision::deny("STONE_MIXED_WITH_ITEMS",
                              with_clause("五色石不得与其它比赛用品同时携带", "stone"));
  }

  if (!kind.has_value() && carried > 0) {
    // 有件但型号未知。这不会立刻导致犯规，但**下游无法判断层序**，
    // 所以在这里就拒：等到放的时候才发现型号不明，那时已经动过机械臂了。
    return GuardDecision::deny("CARRIED_KIND_UNKNOWN", "携带了 " + std::to_string(carried) +
                                                         " 件但型号未观测，无法判定层序");
  }

  return GuardDecision::allow();
}

// ---------------------------------------------------------------- 层序
GuardDecision RuleGuard::check_layer_sequence(int existing_layers, ItemKind next_kind,
                                              int target_layer) const
{
  if (existing_layers < 0 || existing_layers > TOWER_LAYERS) {
    return GuardDecision::deny("LAYER_COUNT_INVALID",
                              "该塔已落位层数 " + std::to_string(existing_layers) +
                                " 超出 0..3，视觉事实不可信");
  }

  // 事实与意图必须一致：视觉看到已有 N 层，请求却要放到别的层。
  if (target_layer != existing_layers) {
    return GuardDecision::deny(
      "LAYER_FACT_MISMATCH", with_clause("视觉看到已落位 " + std::to_string(existing_layers) +
                                           " 层，但请求放到第 " + std::to_string(target_layer) +
                                           " 层（不一致，不得跳过或回退）",
                                         "tower_order"));
  }

  if (existing_layers >= TOWER_LAYERS) {
    return GuardDecision::deny("TOWER_FULL", "该塔已有三层，不能再放（8.1.6b 顺序错不得分）");
  }

  const auto expected = expected_layer_kind(target_layer);
  if (!expected.has_value()) {
    return GuardDecision::deny("LAYER_INDEX_INVALID",
                              "第 " + std::to_string(target_layer) + " 层不存在");
  }
  if (*expected != next_kind) {
    return GuardDecision::deny(
      "LAYER_ORDER_WRONG", with_clause("第 " + std::to_string(target_layer) + " 层应为 " +
                                         to_string(*expected) + "，实际要放 " + to_string(next_kind),
                                       "tower_order"));
  }

  return GuardDecision::allow();
}

// ---------------------------------------------------------------- 支撑
GuardDecision RuleGuard::check_build_zone_extent(double max_extent_m) const
{
  // 3.5.1：塔的垂直投影不得超出建塔处。
  // 判据是**半径**：建塔处 500x500，所以投影的最大水平包络（到中心的最大距离）
  // 不得超过 250 mm。视觉侧 `LayerAlignment::max_extent_m` 给的就是这个半径量，
  // 因此这里与 min(边长)/2 比较，而不是与整条 500 比较 ——
  // 拿 500 去比会让超限一倍的塔被判合格。
  const double limit = rules::FIELD.build_zone_edge_m / 2.0;

  if (!std::isfinite(max_extent_m)) {
    // NaN / Inf 意味着视觉没算出包络。裸比较会让 NaN 恒 false，
    // 于是"未知"被当成"没超限"而放行。必须显式拒。
    return GuardDecision::deny("EXTENT_UNKNOWN",
                              "水平包络非有限值，无法判定是否超出建塔处（不得当作合格）");
  }
  if (max_extent_m < 0.0) {
    return GuardDecision::deny("EXTENT_INVALID", "水平包络为负，数值不可信");
  }
  if (max_extent_m > limit + kEps) {
    return GuardDecision::deny(
      "EXTENT_EXCEEDED", with_clause("水平包络 " + std::to_string(max_extent_m) + " m 超出建塔处半径 " +
                                       std::to_string(limit) + " m",
                                     "tower_footprint"));
  }
  return GuardDecision::allow();
}

GuardDecision RuleGuard::check_alignment_for_stacking(const TowerSite & site) const
{
  // 只有已经有一层以上时"对齐"才有意义：0 层时没有下层可比。
  if (site.layers <= 0) {
    return GuardDecision::allow();
  }

  if (!site.alignment_verified) {
    return GuardDecision::deny(
      "ALIGNMENT_NOT_VERIFIED",
      "层间对齐未验证（可能没看清）。不得在未确认对齐的情况下继续往上叠");
  }

  // 关键一条：alignment_verified 可能来自 SlotOperator 的点云切片粗判。
  // S0 才引入 alignment_precise 来区分"粗判合格"与"棱线/中心证据齐全"。
  // 只查前者会在塔已经歪了的时候继续往上叠，把 90 mm 偏差叠成 180 mm。
  if (!site.alignment_precise) {
    return GuardDecision::deny(
      "ALIGNMENT_NOT_PRECISE",
      "层间对齐只有粗判（点云切片），无棱线/中心精确证据。继续叠塔前必须重新精测");
  }

  return GuardDecision::allow();
}

// ---------------------------------------------------------------- 五色石
GuardDecision RuleGuard::check_stone_pickup(bool protection_qualified,
                                            const RobotView & robot) const
{
  if (!protection_qualified) {
    return GuardDecision::deny(
      "PROTECTION_NOT_QUALIFIED",
      with_clause("保护法则未满足（需 >=2 座本队全塔且 >=1 座在公共建塔处），不得取五色石",
                  "protection"));
  }
  // 3.4.1：五色石由 TR 在地面第二公共区取出；BR 不上地面取料。
  if (robot.role != RobotRole::TR) {
    return GuardDecision::deny("STONE_PICKUP_WRONG_ROBOT",
                              with_clause("五色石只能由 TR 取出", "tr_pickup"));
  }
  // 携带位必须空出来：五色石不能与其它用品混装。
  if (robot.carried > 0) {
    return GuardDecision::deny("STONE_PICKUP_CARRY_NOT_EMPTY",
                              "TR 手上仍有 " + std::to_string(robot.carried) +
                                " 件，必须先清空才能取五色石");
  }
  return GuardDecision::allow();
}

GuardDecision RuleGuard::check_stone_place(RobotRole role, Zone zone, int carried,
                                           std::optional<ItemKind> kind) const
{
  // 3.6.4：五色石最终放到 L2 中央基座。
  if (role != RobotRole::BR) {
    return GuardDecision::deny("STONE_PLACE_WRONG_ROBOT",
                              with_clause("五色石只能由 BR 放上中央基座", "stone_flow"));
  }
  if (zone != Zone::L2 && zone != Zone::CENTRAL_BASE) {
    return GuardDecision::deny("STONE_PLACE_WRONG_ZONE",
                              with_clause("BR 当前在 " + std::string(to_string(zone)) +
                                            "，五色石只能放在 L2 中央基座",
                                          "stone_flow"));
  }
  if (carried != 1 || !kind.has_value() || *kind != ItemKind::STONE) {
    // 手里必须正好是那一颗石。carried!=1 或型号不对都说明状态错了，
    // 此时放下去的是别的东西 —— 比不做危险得多。
    return GuardDecision::deny("STONE_NOT_HELD", "BR 手上不是恰好一颗五色石，不得执行放石");
  }
  return GuardDecision::allow();
}

// ---------------------------------------------------------------- 时间
GuardDecision RuleGuard::check_time(const MatchClock & clock, const ActionBudget & budget) const
{
  if (budget.timeout_s < 0.0 || budget.post_check_window_s < 0.0 || budget.end_reserve_s < 0.0) {
    return GuardDecision::deny("BUDGET_INVALID", "动作时间预算含负值，配置错误");
  }
  if (!std::isfinite(budget.total_s())) {
    return GuardDecision::deny("BUDGET_INVALID", "动作时间预算非有限值，配置错误");
  }

  if (clock.expired()) {
    return GuardDecision::deny("MATCH_EXPIRED",
                              with_clause("比赛时间已到，不再发起新动作", "match_duration"));
  }

  if (!clock.affordable(budget)) {
    // 区分"时间到"与"来不及做这件事"：前者走收尾分支，后者应该换个更小的动作
    // 或直接进入收尾。恢复策略完全不同，所以原因码不能合并。
    return GuardDecision::deny(
      "NOT_ENOUGH_TIME",
      with_clause("剩余可用 " + std::to_string(clock.usable_remaining_s()) + " s，该动作需要 " +
                    std::to_string(budget.total_s()) + " s（含收尾余量 " +
                    std::to_string(budget.end_reserve_s) + " s）",
                  "no_score_on_contact"));
  }

  return GuardDecision::allow();
}

GuardDecision RuleGuard::check_match_open(const MatchClock & clock) const
{
  if (!clock.started()) {
    // 未开赛 = setup 阶段（4.1.1 的 60 秒）。这不是错误状态，
    // 但"比赛动作"不该在 setup 期间执行；由调用方决定是否属于收尾/初始化动作。
    return GuardDecision::deny("MATCH_NOT_STARTED", "比赛尚未开始（setup 阶段），不得执行比赛动作");
  }
  if (clock.expired()) {
    return GuardDecision::deny("MATCH_EXPIRED",
                              with_clause("比赛时间已到，不再接受新动作", "match_duration"));
  }
  return GuardDecision::allow();
}

// ---------------------------------------------------------------- 组合
GuardDecision RuleGuard::check_place_layer(const MatchClock & clock, const RobotView & robot,
                                           const TowerSite & site, ItemKind kind,
                                           int target_layer, const ActionBudget & budget,
                                           double max_extent_m) const
{
  // 顺序有讲究：先查"这件事还该不该做"（时间、区域），再查"这件东西对不对"
  // （携带、层序），最后查"做得对不对"（支撑、对齐）。
  // 反过来会让"时间到了"的报告被"型号不对"盖住，日志里先出现的应该是根因。

  if (auto d = check_time(clock, budget); !d.allowed()) {
    return d;
  }
  if (auto d = check_zone(robot.role, robot.zone, robot.carried); !d.allowed()) {
    return d;
  }
  if (auto d = check_carry(robot.role, robot.carried, robot.carried_kind); !d.allowed()) {
    return d;
  }

  // 手上那件就必须是这次要放的那件。不一致说明"该放 A 却拿了 B"，
  // 若放下去就是层序错（8.1.6b 不得分）。
  if (!robot.carried_kind.has_value() || *robot.carried_kind != kind) {
    return GuardDecision::deny(
      "CARRIED_KIND_MISMATCH", with_clause("手上是 " +
                                             std::string(robot.carried_kind.has_value()
                                                           ? to_string(*robot.carried_kind)
                                                           : "未知") +
                                             "，要放的是 " + to_string(kind),
                                           "tower_order"));
  }

  if (auto d = check_layer_sequence(site.layers, kind, target_layer); !d.allowed()) {
    return d;
  }
  if (auto d = check_build_zone_extent(max_extent_m); !d.allowed()) {
    return d;
  }
  if (auto d = check_alignment_for_stacking(site); !d.allowed()) {
    return d;
  }

  return GuardDecision::allow();
}
}  // namespace nvwa::mission
