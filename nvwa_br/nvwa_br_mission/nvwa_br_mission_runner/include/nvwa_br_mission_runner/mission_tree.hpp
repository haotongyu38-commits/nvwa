// 根行为树：四个分支的固定优先级。
//
// 需求给的顺序是**安全**上的顺序，不是组织上的顺序：
//
//   Root = ReactiveSelector
//   ├── 1. 安全急停        （每 tick 重新评估 -> 天然抢占）
//   ├── 2. 比赛结束处理
//   ├── 3. 有限异常恢复
//   └── 4. 正常任务
//
// 为什么根必须是 **Reactive**Selector
// --------------------------------
// 有记忆的 `Selector` 一旦让第 4 条进入 RUNNING，就再也不会回去评估第 1 条 ——
// 于是急停在"任务正在跑"的时候失效，而那恰好是唯一需要它的时刻。
// 这不是性能取舍，是"急停有效/无效"的分界。
//
// 关于分支体（body）
// ----------------
// 本阶段（P3）只交付**结构**与**引擎**：第 1 条的安全出口已实现（但如实报告
// "未接线"），第 2/3/4 条的分支体由后续阶段注入。没注入的分支**不会**出现在树里，
// 而不是放一个"返回 SUCCESS 的占位叶子" —— 后者会让树在什么都没做的情况下
// 报告"比赛结束处理完成"，是这份设计里最不能接受的一类谎报。
#pragma once

#include <memory>
#include <optional>
#include <string>

#include "nvwa_br_mission_runner/action_node.hpp"
#include "nvwa_br_mission_runner/bt.hpp"
#include "nvwa_br_mission_runner/clock.hpp"
#include "nvwa_br_mission_runner/state_machine.hpp"

namespace nvwa::mission
{
// ---------------------------------------------------------------------------
// 安全出口
// ---------------------------------------------------------------------------
class SafetyEgress
{
public:
  virtual ~SafetyEgress() = default;

  virtual Truth request_stop(double now_s) = 0;
};

using SafetyEgressPtr = std::shared_ptr<SafetyEgress>;

class UnwiredSafetyEgress final : public SafetyEgress
{
public:
  Truth request_stop(double now_s) override
  {
    (void)now_s;
    ++request_count;
    return Truth::UNKNOWN;
  }

  std::uint64_t request_count = 0;
};

// ---------------------------------------------------------------------------
// 恢复预算
// ---------------------------------------------------------------------------
class RecoveryBudget
{
public:
  RecoveryBudget(unsigned max_attempts, double timeout_s);

  void arm(double now_s);

  bool armed() const { return armed_; }
  unsigned attempts() const { return attempts_; }
  unsigned max_attempts() const { return max_attempts_; }
  double timeout_s() const { return timeout_s_; }
  double started_at_s() const { return armed_at_s_; }

  double elapsed_s(double now_s) const;
  double remaining_s(double now_s) const;

  bool can_continue(double now_s) const;
  void record_failure() { ++attempts_; }
  void reset();

  std::string blocked_reason(double now_s) const;

private:
  unsigned max_attempts_ = 1;
  double timeout_s_ = 0.0;
  unsigned attempts_ = 0;
  bool armed_ = false;
  double armed_at_s_ = 0.0;
};

using RecoveryBudgetPtr = std::shared_ptr<RecoveryBudget>;

// ---------------------------------------------------------------------------
// 依赖与分支体
// ---------------------------------------------------------------------------
struct TreeBodies {
  NodePtr closing;
  NodePtr recovery;
  NodePtr mission;
};

struct MissionDeps {
  std::shared_ptr<MatchClock> match;
  std::shared_ptr<MissionStateMachine> machine;
  SafetyEgressPtr safety;
  ActionTransportPtr transport;

  ActionBudget align_budget{4.0, 0.6, 2.0};

  RecoveryBudgetPtr recovery_budget;
};

class BoundedRecovery final : public Node
{
public:
  BoundedRecovery(std::string name, NodePtr body, RecoveryBudgetPtr budget);

  TickStatus tick(Blackboard & bb, const TickContext & ctx) override;
  void halt(Blackboard & bb) override;

  std::size_t child_count() const override { return 1; }
  const Node * child_at(std::size_t index) const override;
  const Node * active_child() const override { return body_.get(); }

  const RecoveryBudget & budget() const { return *budget_; }

private:
  NodePtr body_;
  RecoveryBudgetPtr budget_;
};

// ---------------------------------------------------------------------------
// 建树
// ---------------------------------------------------------------------------
NodePtr build_root_tree(const MissionDeps & deps, TreeBodies bodies);

// ---------------------------------------------------------------------------
// 执行器
// ---------------------------------------------------------------------------
class TreeRunner
{
public:
  TreeRunner(NodePtr root, MissionDeps deps);

  TickStatus tick(Blackboard & bb, double now_s);

  TickStatus last_status() const { return last_status_; }
  std::uint64_t tick_count() const { return tick_count_; }

  const Node * active_leaf() const;
  std::string active_branch() const;

  Node * root() { return root_.get(); }
  const Node * root() const { return root_.get(); }

  void reset(Blackboard & bb);

  const MissionDeps & deps() const { return deps_; }

private:
  NodePtr root_;
  MissionDeps deps_;
  std::uint64_t tick_count_ = 0;
  TickStatus last_status_ = TickStatus::FAILURE;
};
}  // namespace nvwa::mission
