// 放置分支：前置门控 + 异步动作（动作内部自带后验）。
//
// 顺序不能反。门控必须在**提交 goal 之前**判定 —— 提交之后再问"该不该动"，
// 机械臂已经开始动了，答案没有意义。
//
// 三值语义：只有 TRUE 且 may_issue_motion 才放行。UNKNOWN 和 FALSE 一样不许动，
// 因为"看不清"和"放歪了"在"现在能不能动"这件事上结论相同。
//
// shadow_mode 默认 true：门控只**记录**"本来会授权"，不真放行。必须先跑实测看
// 命中率与拒绝原因分布，才允许显式关闭。顺序反了会把系统锁死或直接放开。
#pragma once

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "nvwa_br_mission_runner/action_node.hpp"
#include "nvwa_br_mission_runner/bt.hpp"
#include "nvwa_br_mission_runner/placement_gate.hpp"

namespace nvwa::mission
{
struct PlaceBranchOptions
{
  std::string name = "place";
  ActionRequest request;
  ActionBudget budget;
  ActionTransportPtr transport;
  PostCheck post_check;
  // 从黑板取放置前置事实。必须由调用方提供：没有事实来源就构造不出分支，
  // 而不是给一个"总是 TRUE"的默认实现 —— 那等于关掉门控。
  std::function<PlacementInput(const Blackboard &, const TickContext &)> gather_precondition;
  // 诊断出口：调用方持有它就能读到最近一次判定（含 reason 与 recommended_next_observation）
  std::shared_ptr<PlacementDecision> last_decision;
  bool shadow_mode = true;
};

inline NodePtr make_place_branch(PlaceBranchOptions options)
{
  if (!options.transport) {
    throw std::invalid_argument("place branch: transport 不能为空");
  }
  if (!options.gather_precondition) {
    throw std::invalid_argument("place branch: gather_precondition 不能为空");
  }
  if (!options.post_check) {
    throw std::invalid_argument("place branch: post_check 不能为空（动作必须自带后验）");
  }
  auto decision = options.last_decision ? options.last_decision
                                        : std::make_shared<PlacementDecision>();
  auto gather = options.gather_precondition;
  const bool shadow = options.shadow_mode;

  auto gate = std::make_unique<Condition>(
    options.name + ".gate",
    [gather, decision, shadow](const Blackboard & bb, const TickContext & ctx) {
      *decision = authorize_placement(gather(bb, ctx), shadow);
      // 注意 Truth 在本命名空间里是行为树自己的三值枚举，这里要的是视觉契约那一个。
      return decision->truth == nvwa::facts::TruthValue::TRUE &&
             decision->may_issue_motion;
    });

  auto action = std::make_unique<AsyncActionNode>(
    options.name + ".action", options.request, options.post_check, options.budget,
    options.transport);

  std::vector<NodePtr> children;
  children.push_back(std::move(gate));
  children.push_back(std::move(action));
  return std::make_unique<Sequence>(options.name, std::move(children));
}
}  // namespace nvwa::mission
