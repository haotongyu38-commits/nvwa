// 把黑板里的真实事实装配成放置门控的输入（审查项 10）。
//
// 为什么需要这个文件：`authorize_placement()` 早已存在，`make_place_branch()`
// 也强制要求 `gather_precondition`，但**生产代码里没有人提供它** —— 只有测试
// 自己拼 PlacemencyInput。也就是说门控逻辑写好了，却从来没接到真实数据上。
// 本文件给出唯一的生产装配点，避免每个调用方各自拼一份（那必然语义分叉）。
#pragma once

#include <cmath>
#include <limits>
#include <string>

#include "nvwa_br_mission_runner/blackboard.hpp"
#include "nvwa_br_mission_runner/placement_gate.hpp"

namespace nvwa::mission
{
// 由部署配置决定的门控策略。**故意不给"乐观"默认值**：
// pose_frame_in_robot_frame 默认 false，因为仓库当前没有相机安装标定，
// 位姿仍是 camera_optical_frame(x右/y下/z前)。
struct PlacementPolicy
{
  double max_age_s = 0.30;
  bool pose_frame_in_robot_frame = false;
};

inline PlacementInput gather_placement_input(
  const Blackboard & blackboard, const std::string & tower_slot, double now_s,
  double tolerance_m, bool rule_eligible, const PlacementPolicy & policy)
{
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

  PlacementInput input;
  input.now_s = now_s;
  input.max_age_s = policy.max_age_s;
  input.tolerance_m = tolerance_m;
  input.rule_eligible = rule_eligible;
  input.pose_frame_in_robot_frame = policy.pose_frame_in_robot_frame;
  // 没有对齐事实时，观测时刻**未知**：不许写成 now_s，那会把"没测过"伪装成"刚测过"。
  input.observed_at_s = kNaN;

  input.structure_usable = blackboard.tower_freshness(tower_slot, now_s) == Truth::TRUE;

  const AlignmentFact * fact = blackboard.alignment(tower_slot);
  if (fact == nullptr) {
    return input;  // alignment_valid 保持 false = 根本没测到
  }
  input.observed_at_s = fact->stamp.observed_at_s;
  input.clock_skew = fact->stamp.clock_skew_ahead(now_s);
  input.alignment_valid = fact->valid;
  input.source_level = fact->source_level;
  input.edge_alignment_valid = fact->edge_alignment_valid;
  input.edge_evidence_conflict = fact->edge_evidence_conflict;
  input.center_uncertainty_m = fact->center_uncertainty_m;
  input.center_offset_m = std::hypot(fact->dx_m, fact->dy_m);
  return input;
}
}  // namespace nvwa::mission
