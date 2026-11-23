// 规则守卫：把 V2 里最容易犯规的约束集中成一组**可单测的前置判定**。
//
// 设计原则（与 nvwa_facts/rules.hpp 一致）
// ---------------------------------------------
// 1. **只判规则允许什么，不决定做什么**。守卫回答"这一步能不能做"，不回答"现在该做什么"。
//    后者是行为树。混在一起会导致规则逻辑散落在树里，改规则要翻遍所有节点。
// 2. **每条判定都带条号**。原因码里能看到是哪一条规则拒的，赛后复盘可以逐条对照。
// 3. **宁可拒掉一个合法动作，也不放行一个非法动作**。放行的代价是犯规/丢分，
//    拒绝的代价只是少做一步 —— 这个不对称是本层全部保守取舍的理由。
// 4. **不抛异常**。拒绝是常规控制流，用 `GuardDecision` 表达（见 domain.hpp 的说明）。
//
// 与参考项目 rules.py 的关系
// -------------------------
// 复用 `RuleBook.check_*` 的守卫形态与条号对齐习惯；不复用它的 `ScoreBoard` 当权威
// 记分（8.1.1 的搬运分以裁判记录为准，任务层算的分只能用于决策排序）。
#pragma once

#include <string>
#include <vector>

#include "nvwa_br_mission_runner/clock.hpp"
#include "nvwa_br_mission_runner/domain.hpp"

namespace nvwa::mission
{
// ---------------------------------------------------------------------------
// 保护法则闩锁
// ---------------------------------------------------------------------------
class ProtectionLatch
{
public:
  bool update(const std::vector<TowerSite> & sites, const std::vector<TowerLayerTeams> & teams,
              Team team, bool strict_own_color);

  bool qualified() const { return qualified_; }

  bool satisfied_by_latch() const { return qualified_ && !current_recheck_; }

  int team_towers() const { return team_towers_; }
  int public_towers() const { return public_towers_; }

  void reset();

private:
  bool qualified_ = false;
  bool current_recheck_ = false;
  int team_towers_ = 0;
  int public_towers_ = 0;
};

// ---------------------------------------------------------------------------
// 守卫
// ---------------------------------------------------------------------------
class RuleGuard
{
public:
  explicit RuleGuard(Team team);

  Team team() const { return team_; }

  // ---------------------------------------------------------------- 区域
  GuardDecision check_zone(RobotRole role, Zone zone, int carried) const;

  // ---------------------------------------------------------------- 携带
  GuardDecision check_carry(RobotRole role, int carried, std::optional<ItemKind> kind) const;

  // ---------------------------------------------------------------- 层序
  GuardDecision check_layer_sequence(int existing_layers, ItemKind next_kind,
                                     int target_layer) const;

  // ---------------------------------------------------------------- 支撑
  GuardDecision check_build_zone_extent(double max_extent_m) const;

  GuardDecision check_alignment_for_stacking(const TowerSite & site) const;

  // ---------------------------------------------------------------- 五色石
  GuardDecision check_stone_pickup(bool protection_qualified, const RobotView & robot) const;

  GuardDecision check_stone_place(RobotRole role, Zone zone, int carried,
                                  std::optional<ItemKind> kind) const;

  // ---------------------------------------------------------------- 时间
  GuardDecision check_time(const MatchClock & clock, const ActionBudget & budget) const;

  GuardDecision check_match_open(const MatchClock & clock) const;

  // ---------------------------------------------------------------- 组合
  GuardDecision check_place_layer(const MatchClock & clock, const RobotView & robot,
                                  const TowerSite & site, ItemKind kind, int target_layer,
                                  const ActionBudget & budget,
                                  double max_extent_m) const;

private:
  Team team_;
  bool strict_own_color_ = true;
};
}  // namespace nvwa::mission
