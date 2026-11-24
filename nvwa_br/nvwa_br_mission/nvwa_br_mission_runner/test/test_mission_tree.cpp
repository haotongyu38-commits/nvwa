// 根树：四分支优先级、抢占、安全出口的诚实报告、恢复的双重上界。
#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "nvwa_br_mission_runner/mission_tree.hpp"

namespace nmr = nvwa::mission;

namespace
{
constexpr auto SUCCESS = nmr::TickStatus::SUCCESS;
constexpr auto RUNNING = nmr::TickStatus::RUNNING;
constexpr auto FAILURE = nmr::TickStatus::FAILURE;

class ScriptedLeaf final : public nmr::Node
{
public:
  ScriptedLeaf(std::string name, nmr::TickStatus value) : Node(std::move(name)), value_(value) {}

  nmr::TickStatus tick(nmr::Blackboard &, const nmr::TickContext &) override
  {
    ++ticks;
    return value_;
  }
  void halt(nmr::Blackboard &) override { ++halts; }

  int ticks = 0;
  int halts = 0;

private:
  nmr::TickStatus value_;
};

class SilentTransport final : public nmr::ActionTransport
{
public:
  bool submit(const nmr::ActionRequest &, const nmr::GoalToken & token) override
  {
    submitted.push_back(token);
    return true;
  }
  void cancel(const nmr::GoalToken & token) override { cancelled.push_back(token); }
  std::optional<nmr::ActionOutcome> poll() override { return std::nullopt; }

  std::vector<nmr::GoalToken> submitted;
  std::vector<nmr::GoalToken> cancelled;
};

nmr::MissionDeps deps_with_manual_match()
{
  nmr::MissionDeps deps;
  auto clock = std::make_shared<nmr::ManualClock>(0.0);
  deps.match = std::make_shared<nmr::MatchClock>(clock, 180.0);
  deps.match->start();
  // 状态机**引用**同一个比赛时钟，不能各持一个 ——
  // 两个时钟意味着"守卫认为还有 5 秒、状态机认为已经到点"。
  deps.machine = std::make_shared<nmr::MissionStateMachine>(*deps.match);
  deps.safety = std::make_shared<nmr::UnwiredSafetyEgress>();
  deps.transport = std::make_shared<SilentTransport>();
  deps.recovery_budget = std::make_shared<nmr::RecoveryBudget>(2, 12.0);
  return deps;
}

nmr::TreeBodies bodies(nmr::NodePtr mission, nmr::NodePtr recovery = nullptr,
                       nmr::NodePtr closing = nullptr)
{
  nmr::TreeBodies b;
  b.mission = std::move(mission);
  b.recovery = std::move(recovery);
  b.closing = std::move(closing);
  return b;
}
}  // namespace

// ---------------------------------------------------------------------------
// 结构
// ---------------------------------------------------------------------------
TEST(MissionTreeTest, RequiresSafetyEgress)
{
  auto deps = deps_with_manual_match();
  deps.safety = nullptr;
  // 没有安全出口的树不能构造：第 1 条会退化成"条件成立就报 SUCCESS"，
  // 也就是"报告已经安全但什么都没做"。
  EXPECT_THROW(nmr::build_root_tree(deps, bodies(nullptr)), std::invalid_argument);
}

TEST(MissionTreeTest, RootIsAlwaysReactiveSelector)
{
  auto deps = deps_with_manual_match();
  auto root = nmr::build_root_tree(deps, bodies(nullptr));

  // 哪怕只有安全分支也要保持 ReactiveSelector —— 它是"每 tick 重新评估"的唯一保证。
  EXPECT_NE(dynamic_cast<nmr::ReactiveSelector *>(root.get()), nullptr);
  ASSERT_NE(root->find("1_safety"), nullptr);
}

TEST(MissionTreeTest, UninjectedBranchesAreAbsentNotFakes)
{
  auto deps = deps_with_manual_match();
  auto root = nmr::build_root_tree(deps, bodies(nullptr));

  // 没有分支体就不该有对应分支。
  // 放一个"返回 SUCCESS 的占位叶子"会让树在什么都没做的情况下报告收尾完成。
  EXPECT_EQ(root->find("2_closing"), nullptr);
  EXPECT_EQ(root->find("3_recovery"), nullptr);
  EXPECT_EQ(root->find("4_mission"), nullptr);
  EXPECT_EQ(root->child_count(), 1u);
}

TEST(MissionTreeTest, InjectedBranchesAppear)
{
  auto deps = deps_with_manual_match();
  auto root = nmr::build_root_tree(
    deps, bodies(std::make_unique<ScriptedLeaf>("m", RUNNING),
                 std::make_unique<ScriptedLeaf>("r", FAILURE),
                 std::make_unique<ScriptedLeaf>("c", SUCCESS)));

  ASSERT_NE(root->find("1_safety"), nullptr);
  ASSERT_NE(root->find("2_closing"), nullptr);
  ASSERT_NE(root->find("3_recovery"), nullptr);
  ASSERT_NE(root->find("4_mission"), nullptr);
}

// ---------------------------------------------------------------------------
// 安全分支
// ---------------------------------------------------------------------------
TEST(MissionTreeTest, SafetyBranchNeedsEstop)
{
  auto deps = deps_with_manual_match();
  auto * egress = static_cast<nmr::UnwiredSafetyEgress *>(deps.safety.get());
  auto root = nmr::build_root_tree(deps, bodies(nullptr));
  nmr::Blackboard bb;

  EXPECT_EQ(root->tick(bb, nmr::TickContext{0.0, 1}), FAILURE);
  EXPECT_EQ(egress->request_count, 0u) << "没有急停时不该请求停止";
}

TEST(MissionTreeTest, SafetyHoldRequestsStopEveryTick)
{
  auto deps = deps_with_manual_match();
  auto * egress = static_cast<nmr::UnwiredSafetyEgress *>(deps.safety.get());
  auto root = nmr::build_root_tree(deps, bodies(nullptr));
  nmr::Blackboard bb;
  bb.set_estop(true);

  // 安全分支必须"持续保持"：一次性发一条零速会被下一条速度指令覆盖。
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(root->tick(bb, nmr::TickContext{static_cast<double>(i), 0}), RUNNING);
  }
  EXPECT_EQ(egress->request_count, 3u);
}

TEST(MissionTreeTest, UnwiredEgressNeverReportsSafetyAchieved)
{
  auto deps = deps_with_manual_match();
  auto unconfirmed = std::make_shared<nmr::UnwiredSafetyEgress>();
  deps.safety = unconfirmed;
  auto root = nmr::build_root_tree(deps, bodies(nullptr));
  nmr::Blackboard bb;
  bb.set_estop(true);

  // 未接线时 N 次 tick 都是 RUNNING，原因码明说"未确认"。
  // "我请求了停"和"车停了"是两件事 —— 这里绝不能返回 SUCCESS。
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(root->tick(bb, nmr::TickContext{static_cast<double>(i), 0}), RUNNING);
  }
  const auto * safety = root->find("1_safety");
  ASSERT_NE(safety, nullptr);
  const auto * hold = safety->find("safety_hold");
  ASSERT_NE(hold, nullptr);
  EXPECT_EQ(hold->last_reason(), "STOP_UNCONFIRMED");
}

TEST(MissionTreeTest, ConfirmedEgressCompletesSafetyBranch)
{
  auto deps = deps_with_manual_match();

  // 一个"已确认静止"的出口，用来验证安全分支的另外两条路径。
  struct Confirmed final : public nmr::SafetyEgress
  {
    nmr::Truth value = nmr::Truth::TRUE;
    nmr::Truth request_stop(double) override { return value; }
  };
  auto confirmed = std::make_shared<Confirmed>();
  deps.safety = confirmed;
  auto root = nmr::build_root_tree(deps, bodies(nullptr));
  nmr::Blackboard bb;
  bb.set_estop(true);

  EXPECT_EQ(root->tick(bb, nmr::TickContext{0.0, 0}), SUCCESS);

  confirmed->value = nmr::Truth::FALSE;  // 明确还在动
  EXPECT_EQ(root->tick(bb, nmr::TickContext{1.0, 0}), RUNNING);
  const auto * hold = root->find("safety_hold");
  ASSERT_NE(hold, nullptr);
  EXPECT_EQ(hold->last_reason(), "STOP_COMMANDED_MOVING");
}

// ---------------------------------------------------------------------------
// 抢占
// ---------------------------------------------------------------------------
TEST(MissionTreeTest, EstopPreemptsRunningMission)
{
  auto deps = deps_with_manual_match();
  auto * mission = new ScriptedLeaf("mission_body", RUNNING);
  auto root = nmr::build_root_tree(deps, bodies(nmr::NodePtr(mission)));
  nmr::Blackboard bb;

  EXPECT_EQ(root->tick(bb, nmr::TickContext{0.0, 0}), RUNNING);
  EXPECT_EQ(mission->ticks, 1);

  // 急停：第 1 条接管，第 4 条被 halt。
  bb.set_estop(true);
  EXPECT_EQ(root->tick(bb, nmr::TickContext{0.1, 0}), RUNNING);
  EXPECT_EQ(mission->halts, 1) << "急停必须 halt 掉正在跑的任务分支";
  EXPECT_EQ(mission->ticks, 1) << "被抢占后任务分支不该继续被 tick";
}

TEST(MissionTreeTest, EstopPreemptionCancelsInflightGoal)
{
  auto deps = deps_with_manual_match();
  auto * transport = static_cast<SilentTransport *>(deps.transport.get());

  nmr::ActionRequest request;
  request.kind = "ALIGN";
  request.target_id = "l1_public_1";

  nmr::ActionBudget budget;
  budget.timeout_s = 10.0;
  budget.post_check_window_s = 0.5;

  auto action = std::make_unique<nmr::AsyncActionNode>(
    "align_tower", request,
    [](const nmr::Blackboard &, double) {
      return nmr::PostCheckResult{nmr::Truth::UNKNOWN, "waiting", nmr::FactStamp{}};
    },
    budget, deps.transport);
  auto * action_raw = action.get();

  auto root = nmr::build_root_tree(deps, bodies(std::move(action)));
  nmr::Blackboard bb;

  EXPECT_EQ(root->tick(bb, nmr::TickContext{0.0, 0}), RUNNING);
  ASSERT_TRUE(action_raw->in_flight());
  EXPECT_TRUE(transport->cancelled.empty());

  bb.set_estop(true);
  EXPECT_EQ(root->tick(bb, nmr::TickContext{0.1, 0}), RUNNING);

  // 端到端的一条链：急停 -> ReactiveSelector 抢占 -> halt 任务子树
  // -> AsyncActionNode::halt -> transport cancel。
  // 少了任何一环，"急停"就只是把状态标成失败而车还在动。
  EXPECT_FALSE(action_raw->in_flight());
  ASSERT_EQ(transport->cancelled.size(), 1u);
  EXPECT_EQ(transport->cancelled.front(), transport->submitted.front());
}

// ---------------------------------------------------------------------------
// 比赛结束
// ---------------------------------------------------------------------------
TEST(MissionTreeTest, ClosingBranchNeedsMatchExpiry)
{
  auto deps = deps_with_manual_match();
  auto clock = std::make_shared<nmr::ManualClock>(0.0);
  deps.match = std::make_shared<nmr::MatchClock>(clock, 180.0);
  deps.match->start();
  deps.machine = std::make_shared<nmr::MissionStateMachine>(*deps.match);

  auto * closing = new ScriptedLeaf("closing_body", SUCCESS);
  auto root = nmr::build_root_tree(deps, bodies(nullptr, nullptr, nmr::NodePtr(closing)));
  nmr::Blackboard bb;

  EXPECT_EQ(root->tick(bb, nmr::TickContext{0.0, 0}), FAILURE);
  EXPECT_EQ(closing->ticks, 0) << "比赛没结束时不该进收尾分支";

  clock->advance(181.0);
  EXPECT_EQ(root->tick(bb, nmr::TickContext{181.0, 0}), SUCCESS);
  EXPECT_EQ(closing->ticks, 1);
}

// ---------------------------------------------------------------------------
// 恢复分支
// ---------------------------------------------------------------------------
TEST(MissionTreeTest, RecoveryBranchOnlyWhileRecovering)
{
  auto deps = deps_with_manual_match();
  auto * recovery = new ScriptedLeaf("recovery_body", SUCCESS);
  auto root = nmr::build_root_tree(deps, bodies(nullptr, nmr::NodePtr(recovery)));
  nmr::Blackboard bb;

  EXPECT_EQ(root->tick(bb, nmr::TickContext{0.0, 0}), FAILURE);
  EXPECT_EQ(recovery->ticks, 0) << "健康时不该进恢复分支";

  deps.machine->begin_recovery("TEST");
  deps.recovery_budget->arm(1.0);
  EXPECT_EQ(root->tick(bb, nmr::TickContext{1.0, 0}), SUCCESS);
  EXPECT_EQ(recovery->ticks, 1);
  // 恢复成功后预算自动清零并由树重置，下一轮恢复可以重新开始。
  EXPECT_FALSE(deps.recovery_budget->armed());
}

TEST(MissionTreeTest, RecoveryRequiresArmedBudget)
{
  auto deps = deps_with_manual_match();
  auto * recovery = new ScriptedLeaf("recovery_body", SUCCESS);
  auto root = nmr::build_root_tree(deps, bodies(nullptr, nmr::NodePtr(recovery)));
  nmr::Blackboard bb;
  deps.machine->begin_recovery("TEST");

  // 没 arm 就拒绝执行，而不是"当作 0 次已用"直接开跑 ——
  // 后者会让恢复在无人计账的情况下无限重试。
  EXPECT_EQ(root->tick(bb, nmr::TickContext{0.0, 0}), FAILURE);
  EXPECT_EQ(recovery->ticks, 0);
  const auto * attempt = root->find("recovery_attempt");
  ASSERT_NE(attempt, nullptr);
  EXPECT_EQ(attempt->last_reason(), "RECOVERY_NOT_ARMED");
}

TEST(MissionTreeTest, RecoveryIsBoundedByAttempts)
{
  auto deps = deps_with_manual_match();
  deps.recovery_budget = std::make_shared<nmr::RecoveryBudget>(2, 12.0);
  auto * recovery = new ScriptedLeaf("recovery_body", FAILURE);
  auto root = nmr::build_root_tree(deps, bodies(nullptr, nmr::NodePtr(recovery)));
  nmr::Blackboard bb;
  deps.machine->begin_recovery("TEST");
  deps.recovery_budget->arm(0.0);

  // 第 1 次失败 -> 还有次数，RUNNING（继续下一轮）
  EXPECT_EQ(root->tick(bb, nmr::TickContext{0.0, 0}), RUNNING);
  // 第 2 次失败 -> 用尽，FAILURE
  EXPECT_EQ(root->tick(bb, nmr::TickContext{1.0, 0}), FAILURE);
  // 第 3 次：**不再 tick 恢复体**。
  //
  // 这一条是这个用例的核心。父组合节点在失败时会 halt 子节点，
  // 如果预算存在装饰节点里就会被清零、上限永远到不了 —— 那是真实的死循环。
  EXPECT_EQ(root->tick(bb, nmr::TickContext{2.0, 0}), FAILURE);
  EXPECT_EQ(recovery->ticks, 2) << "耗尽之后不许再 tick 恢复体";
  EXPECT_EQ(deps.recovery_budget->attempts(), 2u);
}

TEST(MissionTreeTest, RecoveryIsBoundedByTime)
{
  auto deps = deps_with_manual_match();
  deps.recovery_budget = std::make_shared<nmr::RecoveryBudget>(100, 5.0);
  auto * recovery = new ScriptedLeaf("recovery_body", RUNNING);
  auto root = nmr::build_root_tree(deps, bodies(nullptr, nmr::NodePtr(recovery)));
  nmr::Blackboard bb;
  deps.machine->begin_recovery("TEST");
  deps.recovery_budget->arm(0.0);

  EXPECT_EQ(root->tick(bb, nmr::TickContext{0.0, 0}), RUNNING);
  EXPECT_EQ(root->tick(bb, nmr::TickContext{4.0, 0}), RUNNING);
  // 超时：halt 恢复体并失败。没有时间上界的话，恢复自己会吃光 180 秒。
  EXPECT_EQ(root->tick(bb, nmr::TickContext{6.0, 0}), FAILURE);
  EXPECT_GE(recovery->halts, 1);
  EXPECT_EQ(deps.recovery_budget->blocked_reason(6.0), "RECOVERY_TIME_EXHAUSTED");
}

TEST(RecoveryBudgetTest, DoubleArmDoesNotResetStart)
{
  nmr::RecoveryBudget budget(3, 10.0);
  budget.arm(100.0);
  budget.arm(105.0);   // 重复 arm 不重置起点
  EXPECT_DOUBLE_EQ(budget.started_at_s(), 100.0);
  EXPECT_DOUBLE_EQ(budget.remaining_s(104.0), 6.0);
}

TEST(RecoveryBudgetTest, InvalidParametersThrow)
{
  EXPECT_THROW(nmr::RecoveryBudget(0, 10.0), std::invalid_argument);
  EXPECT_THROW(nmr::RecoveryBudget(2, 0.0), std::invalid_argument);
  EXPECT_THROW(nmr::RecoveryBudget(2, -1.0), std::invalid_argument);
}

TEST(RecoveryBudgetTest, ResetRearms)
{
  nmr::RecoveryBudget budget(2, 10.0);
  budget.arm(0.0);
  budget.record_failure();
  budget.record_failure();
  EXPECT_FALSE(budget.can_continue(1.0));

  budget.reset();
  EXPECT_FALSE(budget.armed());
  EXPECT_EQ(budget.attempts(), 0u);
  budget.arm(5.0);
  EXPECT_TRUE(budget.can_continue(6.0));
}

// ---------------------------------------------------------------------------
// 任务分支与状态机同步
// ---------------------------------------------------------------------------
TEST(MissionTreeTest, MissionBranchClosesOnEstopEvenBeforeMachineSync)
{
  auto deps = deps_with_manual_match();
  auto * mission = new ScriptedLeaf("mission_body", RUNNING);
  auto root = nmr::build_root_tree(deps, bodies(nmr::NodePtr(mission)));
  nmr::Blackboard bb;

  // 只把黑板置急停，状态机还没同步（health 仍是 OK）。
  // 任务分支的条件必须同时查两处，否则会出现"状态机说在任务里 -> 继续干"。
  bb.set_estop(true);
  root->tick(bb, nmr::TickContext{0.0, 0});
  EXPECT_EQ(mission->ticks, 0);
}

TEST(TreeRunnerTest, SyncsEstopIntoStateMachine)
{
  auto deps = deps_with_manual_match();
  ASSERT_EQ(deps.machine->health(), nmr::HealthState::OK);

  nmr::TreeRunner runner(nmr::build_root_tree(deps, bodies(nullptr)), deps);
  nmr::Blackboard bb;
  bb.set_estop(true);

  runner.tick(bb, 0.0);
  // 行为树走了安全分支的同时，状态机必须也知道 —— 否则两处状态不一致，
  // 之后所有基于状态机的判断都会错，且极难归因。
  EXPECT_EQ(deps.machine->health(), nmr::HealthState::ESTOP);
}

TEST(TreeRunnerTest, CountsTicksConsecutively)
{
  auto deps = deps_with_manual_match();
  nmr::TreeRunner runner(nmr::build_root_tree(deps, bodies(nullptr)), deps);
  nmr::Blackboard bb;

  for (int i = 0; i < 4; ++i) {
    runner.tick(bb, static_cast<double>(i) * 0.1);
  }
  EXPECT_EQ(runner.tick_count(), 4u);
}

TEST(TreeRunnerTest, ActiveBranchWalksToRunningLeaf)
{
  auto deps = deps_with_manual_match();
  auto * mission = new ScriptedLeaf("mission_body", RUNNING);
  nmr::TreeRunner runner(nmr::build_root_tree(deps, bodies(nmr::NodePtr(mission))), deps);
  nmr::Blackboard bb;

  runner.tick(bb, 0.0);
  // 从根一路 active_child() 下去，落在真正在跑的叶子上。
  EXPECT_EQ(runner.active_branch(), "mission_body");

  // 急停后落在安全分支的保持叶子上。
  bb.set_estop(true);
  runner.tick(bb, 0.1);
  EXPECT_EQ(runner.active_branch(), "safety_hold");
}

TEST(TreeRunnerTest, ResetHaltsAndRewinds)
{
  auto deps = deps_with_manual_match();
  auto * mission = new ScriptedLeaf("mission_body", RUNNING);
  nmr::TreeRunner runner(nmr::build_root_tree(deps, bodies(nmr::NodePtr(mission))), deps);
  nmr::Blackboard bb;

  runner.tick(bb, 0.0);
  ASSERT_EQ(mission->ticks, 1);

  runner.reset(bb);
  EXPECT_EQ(runner.tick_count(), 0u);
  EXPECT_EQ(mission->halts, 1);

  runner.tick(bb, 0.0);
  EXPECT_EQ(mission->ticks, 2) << "重置后重新进入应当是全新一轮";
}

TEST(TreeRunnerTest, NullRootThrows)
{
  auto deps = deps_with_manual_match();
  EXPECT_THROW(nmr::TreeRunner(nullptr, deps), std::invalid_argument);
}
