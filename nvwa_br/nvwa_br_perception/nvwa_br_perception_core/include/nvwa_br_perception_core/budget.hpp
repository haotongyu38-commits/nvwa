// 节拍账（D）：180 s 到底能干多少事，以及"要达标必须多快"。
//
// 为什么这部分必须在代码里而不只在文档里
// ------------------------------------
// 因为它是**唯一能证伪策略的量化工具**。文档里的表格一改就过时，而这里可以随时跑：
//
//   ros2 run nvwa_br_perception_core meic_vision_budget
//
// 它会打印每段的用时、整轮节拍、以及"要在 180 s 内完成 N 座塔 + 五色石，每一项操作
// 必须多快"。参数全部来自 vision.yaml 的 scheme.budget；出厂值是保守初值，
// **必须真机实测替换后才可用于策略决策**。
//
// V3 规则对节拍账的两条硬约束（R1/R3 的量化后果）
// ---------------------------------------------
// 1. **BR 不去储存区、不去棋盘**（3.4.1 + 3.4.4 + 3.4.5）。它只在"传递区  建塔处"
//    之间往返。把"去储存区取料"算进 BR 的账里在规则上**根本不成立**：既违 3.4.4
//    （BR 在地面区不得携带），又把 TR 的活算到了 BR 头上。
// 2. **保护法则是五色石的前置资格**（3.6.1 / 术语 23）。所以"1 座塔 + 五色石"这种账
//    **不合法**。合法的组合只有"≥2 座本队全塔（≥1 座在公共建塔处）+ 五色石"。
//
// 由此得到的结论很硬：**180 s 内能否拿到五色石，取决于能否把单塔节拍压到 ~65 s 以内。**
// 本模块把那句话变成数字。
#pragma once

#include <array>
#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

struct Leg {
  std::string name;
  double seconds = 0.0;
  bool scalable = false;
  std::string note;

  const std::string & clause() const;
};

struct TowerCycle {
  std::string level;
  std::vector<Leg> legs;

  double total_s() const;
  double scalable_s() const;
  double fixed_s() const;
  double scaled(double factor) const;
  std::string table() const;
};

struct Scenario {
  std::string name;
  std::vector<std::string> towers;
  bool with_stone = false;
  double total_s = 0.0;
  double budget_s = 0.0;
  bool legal = true;
  std::string note;

  double slack_s() const;
  bool feasible() const;
};

class BudgetPlanner
{
public:
  explicit BudgetPlanner(const common::config::BudgetConfig & config = common::config::BudgetConfig{});

  const common::config::BudgetConfig & config() const;
  double match_s() const;

  TowerCycle tower_cycle(const std::string & level = "L1", bool first_tower = true) const;

  std::vector<Leg> stone_legs() const;

  Scenario scenario(
    const std::string & name, const std::vector<std::string> & towers, bool with_stone,
    bool legal = true, const std::string & note = "") const;

  std::vector<Scenario> scenarios() const;

  double required_scale(const std::vector<std::string> & towers, bool with_stone) const;

  std::string report() const;

private:
  Leg travel_to_transfer() const;
  Leg travel_to_build() const;
  std::vector<Leg> climb(const std::string & level) const;

  common::config::BudgetConfig config_;
  double match_s_;
};
}  // namespace nvwa::perception
