#include "nvwa_br_mission_runner/mission_tree.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>
#include <vector>

namespace nvwa::mission
{
namespace
{
using TickFn = std::function<LeafResult(Blackboard &, const TickContext &)>;
using PredFn = std::function<bool(const Blackboard &, const TickContext &)>;

std::unique_ptr<Condition> make_condition(std::string name, PredFn pred, std::string reason)
{
  auto node = std::make_unique<Condition>(std::move(name), std::move(pred));
  node->with_reason(std::move(reason));
  return node;
}
}  // namespace

// ---------------------------------------------------------------------------
// RecoveryBudget
// ---------------------------------------------------------------------------
RecoveryBudget::RecoveryBudget(unsigned max_attempts, double timeout_s)
: max_attempts_(max_attempts), timeout_s_(timeout_s)
{
  if (max_attempts_ == 0U) {
    throw std::invalid_argument("RecoveryBudget 的 max_attempts 必须 >= 1");
  }
  if (!(timeout_s_ > 0.0)) {
    // 0 或负的时间上界等于"不许恢复"，而那从来不是本意，只可能是漏填。
    throw std::invalid_argument("RecoveryBudget 的 timeout_s 必须 > 0");
  }
}

void RecoveryBudget::arm(double now_s)
{
  if (armed_) {
    // 重复 arm **不**重置起点。否则"每 tick arm 一次"就会把时间上界变成无限，
    // 而这正是它要防的那种失败。
    return;
  }
  armed_ = true;
  armed_at_s_ = now_s;
  attempts_ = 0;
}

double RecoveryBudget::elapsed_s(double now_s) const
{
  if (!armed_) {
    return 0.0;
  }
  return now_s - armed_at_s_;
}

double RecoveryBudget::remaining_s(double now_s) const
{
  if (!armed_) {
    return 0.0;
  }
  return std::max(0.0, timeout_s_ - elapsed_s(now_s));
}

bool RecoveryBudget::can_continue(double now_s) const
{
  if (!armed_) {
    return false;
  }
  if (attempts_ >= max_attempts_) {
    return false;
  }
  return elapsed_s(now_s) <= timeout_s_ + 1e-9;
}

std::string RecoveryBudget::blocked_reason(double now_s) const
{
  if (!armed_) {
    // 未 arm 时拒绝执行，而不是"当作 0 次已用"直接开跑 ——
    // 后者会让恢复在无人计账的情况下无限重试。
    return "RECOVERY_NOT_ARMED";
  }
  if (attempts_ >= max_attempts_) {
    return "RECOVERY_ATTEMPTS_EXHAUSTED";
  }
  if (elapsed_s(now_s) > timeout_s_ + 1e-9) {
    return "RECOVERY_TIME_EXHAUSTED";
  }
  return std::string{};
}

void RecoveryBudget::reset()
{
  attempts_ = 0;
  armed_ = false;
  armed_at_s_ = 0.0;
}

// ---------------------------------------------------------------------------
// BoundedRecovery
// ---------------------------------------------------------------------------
BoundedRecovery::BoundedRecovery(std::string name, NodePtr body, RecoveryBudgetPtr budget)
: Node(std::move(name)), body_(std::move(body)), budget_(std::move(budget))
{
  if (!body_) {
    throw std::invalid_argument("BoundedRecovery 需要非空恢复体");
  }
  if (!budget_) {
    throw std::invalid_argument("BoundedRecovery 需要非空 RecoveryBudget");
  }
}

const Node * BoundedRecovery::child_at(std::size_t index) const
{
  return index == 0 ? body_.get() : nullptr;
}

TickStatus BoundedRecovery::tick(Blackboard & bb, const TickContext & ctx)
{
  if (!budget_->can_continue(ctx.now_s)) {
    // 预算用尽：**不再** tick 恢复体。这就是"重试耗尽"的落点。
    set_reason(budget_->blocked_reason(ctx.now_s));
    body_->halt(bb);
    return TickStatus::FAILURE;
  }

  const TickStatus status = body_->tick(bb, ctx);

  if (status == TickStatus::SUCCESS) {
    budget_->reset();
    clear_reason();
    return TickStatus::SUCCESS;
  }
  if (status == TickStatus::RUNNING) {
    return TickStatus::RUNNING;
  }

  // 恢复体失败：记一次尝试。
  budget_->record_failure();
  body_->halt(bb);

  if (!budget_->can_continue(ctx.now_s)) {
    set_reason(budget_->blocked_reason(ctx.now_s));
    return TickStatus::FAILURE;
  }
  set_reason("RECOVERY_RETRYING");
  return TickStatus::RUNNING;
}

void BoundedRecovery::halt(Blackboard & bb)
{
  body_->halt(bb);
  // **不重置预算**。这一行是这个类存在的全部理由：
  // 父组合节点在失败时会 halt 我们，如果这里把 attempts_ 清零，
  // 上限就永远到不了，恢复会无限重试把 180 秒烧光。
  // 预算的清零只由 `RecoveryBudget::reset()` 完成（恢复成功或外部重新开赛）。
}

NodePtr build_root_tree(const MissionDeps & deps, TreeBodies bodies)
{
  if (!deps.safety) {
    // 没有安全出口的树不能构造：第 1 条分支会变成"条件成立就返回 SUCCESS"，
    // 也就是"报告已经安全但什么都没做"。
    throw std::invalid_argument("build_root_tree 需要非空 SafetyEgress");
  }

  std::shared_ptr<MissionStateMachine> machine = deps.machine;
  std::shared_ptr<MatchClock> match = deps.match;

  std::vector<NodePtr> branches;

  // -------------------------------------------------------------------------
  // 1. 安全急停 —— 最高优先级，每 tick 重新评估
  // -------------------------------------------------------------------------
  {
    std::vector<NodePtr> parts;

    parts.push_back(make_condition(
      "estop",
      [](const Blackboard & bb, const TickContext &) { return bb.estop(); },
      "ESTOP_NOT_RAISED"));

    SafetyEgressPtr egress = deps.safety;
    parts.push_back(std::make_unique<FunctionNode>(
      "safety_hold",
      [egress](Blackboard &, const TickContext & ctx) -> LeafResult {
        // **每 tick 都请求停止**，不是一次。
        // 一次性发一条零速会被下一条速度指令覆盖 —— 于是"急停"只在那一瞬间成立。
        const Truth stopped = egress->request_stop(ctx.now_s);

        if (stopped == Truth::TRUE) {
          // 已确认静止。安全分支达成，但**仍然**会在下一 tick 重新评估
          // （根是 ReactiveSelector，且 estop 条件成立时任务分支永远轮不到）。
          return LeafResult{TickStatus::SUCCESS, "STOP_CONFIRMED"};
        }
        if (stopped == Truth::FALSE) {
          return LeafResult{TickStatus::RUNNING, "STOP_COMMANDED_MOVING"};
        }
        // UNKNOWN：未接线或没有反馈。
        // 继续返回 RUNNING（保持请求），而不是 SUCCESS —— "我请求了停"不等于"车停了"。
        return LeafResult{TickStatus::RUNNING, "STOP_UNCONFIRMED"};
      }));

    branches.push_back(std::make_unique<ReactiveSequence>("1_safety", std::move(parts)));
  }

  // -------------------------------------------------------------------------
  // 2. 比赛结束处理
  // -------------------------------------------------------------------------
  // 只有在**分支体已注入**时才加入。放一个"返回 SUCCESS 的占位"会让树在
  // 什么都没做的情况下报告"收尾完成"，那是谎报，不是占位。
  if (match && bodies.closing) {
    std::vector<NodePtr> parts;
    parts.push_back(make_condition(
      "match_time_up", [match](const Blackboard &, const TickContext &) { return match->expired(); },
      "MATCH_STILL_RUNNING"));
    parts.push_back(std::move(bodies.closing));
    branches.push_back(std::make_unique<ReactiveSequence>("2_closing", std::move(parts)));
  }

  // -------------------------------------------------------------------------
  // 3. 有限异常恢复
  // -------------------------------------------------------------------------
  if (machine && bodies.recovery) {
    if (!deps.recovery_budget) {
      // 有恢复体却没有预算，等于"无限次恢复"。宁可构造失败也不要放一个
      // 会烧光 180 秒的分支进去。
      throw std::invalid_argument("注入了 recovery 分支体时必须提供 recovery_budget");
    }

    std::vector<NodePtr> parts;
    parts.push_back(make_condition(
      "recovery_pending",
      [machine](const Blackboard &, const TickContext &) {
        return machine->health() == HealthState::RECOVERING;
      },
      "NOT_RECOVERING"));

    // 次数与时间**双**约束，且由任务状态持有（不放在装饰节点里，见 RecoveryBudget）。
    parts.push_back(std::make_unique<BoundedRecovery>(
      "recovery_attempt", std::move(bodies.recovery), deps.recovery_budget));

    branches.push_back(std::make_unique<ReactiveSequence>("3_recovery", std::move(parts)));
  }

  // -------------------------------------------------------------------------
  // 4. 正常任务
  // -------------------------------------------------------------------------
  if (machine && bodies.mission) {
    std::vector<NodePtr> parts;
    parts.push_back(make_condition(
      "mission_open",
      [machine](const Blackboard & bb, const TickContext &) {
        // 两个条件都要：状态机说"在任务里"，且黑板说"没有急停"。
        // 只查状态机不够（急停可能刚置位、状态机还没同步）；
        // 只查黑板不够（比赛可能已经结束）。
        return machine->mission_active() && !bb.estop();
      },
      "MISSION_NOT_OPEN"));
    parts.push_back(std::move(bodies.mission));
    branches.push_back(std::make_unique<ReactiveSequence>("4_mission", std::move(parts)));
  }

  // -------------------------------------------------------------------------
  // 组装
  // -------------------------------------------------------------------------
  // 根永远是 ReactiveSelector。哪怕只有安全分支，也要保持这个类型：
  // 它是"抢占每 tick 都成立"的唯一保证，不能因为分支少就换成 Sequence。
  return std::make_unique<ReactiveSelector>("root", std::move(branches));
}

// ---------------------------------------------------------------------------
// TreeRunner
// ---------------------------------------------------------------------------
TreeRunner::TreeRunner(NodePtr root, MissionDeps deps) : root_(std::move(root)), deps_(std::move(deps))
{
  if (!root_) {
    throw std::invalid_argument("TreeRunner 需要非空根节点");
  }
}

TickStatus TreeRunner::tick(Blackboard & bb, double now_s)
{
  // 急停同步：黑板说急停 -> 状态机必须进 ESTOP。
  //
  // 做在这里而不是让调用方各自记得，是因为"漏一次"的表现是
  // "行为树走了安全分支，而状态机还以为自己在正常任务里" —— 两处状态不一致，
  // 之后所有基于状态机的判断都会错，而且极难归因。
  if (deps_.machine && bb.estop() && !deps_.machine->terminated() &&
      deps_.machine->health() != HealthState::ESTOP) {
    deps_.machine->trigger_estop("BLACKBOARD_ESTOP");
  }

  const TickContext ctx{now_s, ++tick_count_};
  last_status_ = root_->tick(bb, ctx);
  return last_status_;
}

const Node * TreeRunner::active_leaf() const
{
  const Node * node = root_.get();
  // 上限用 tick 数以外的常数防止将来某类节点写错 `active_child()` 造成死循环。
  for (int depth = 0; node != nullptr && depth < 64; ++depth) {
    const Node * next = node->active_child();
    if (next == nullptr) {
      return node;
    }
    node = next;
  }
  return node;
}

std::string TreeRunner::active_branch() const
{
  const Node * leaf = active_leaf();
  return leaf == nullptr ? std::string{} : leaf->name();
}

void TreeRunner::reset(Blackboard & bb)
{
  root_->halt(bb);
  tick_count_ = 0;
  last_status_ = TickStatus::FAILURE;
}
}  // namespace nvwa::mission
