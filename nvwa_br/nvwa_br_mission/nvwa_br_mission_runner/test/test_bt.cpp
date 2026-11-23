// 行为树引擎：组合语义、记忆、抢占、重试、超时。
//
// 全部用显式 `TickContext{now_s}` 驱动，没有真实等待 —— 一个"超时"用例
// 是微秒级完成的。这是把引擎做成纯 C++ 的直接收益。
#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "nvwa_br_mission_runner/bt.hpp"

namespace nmr = nvwa::mission;

namespace
{
class ScriptedLeaf final : public nmr::Node
{
public:
  ScriptedLeaf(std::string name, std::vector<nmr::TickStatus> script)
  : Node(std::move(name)), script_(std::move(script))
  {
  }

  nmr::TickStatus tick(nmr::Blackboard &, const nmr::TickContext &) override
  {
    ++ticks;
    if (script_.empty()) {
      return script_.back();  // 脚本用尽后保持最后一个值
    }
    const auto value = script_.front();
    if (script_.size() > 1) {
      script_.erase(script_.begin());
    }
    return value;
  }

  void halt(nmr::Blackboard &) override { ++halts; }

  int ticks = 0;
  int halts = 0;

private:
  std::vector<nmr::TickStatus> script_;
};

std::vector<nmr::NodePtr> kids(std::initializer_list<nmr::Node *> nodes)
{
  std::vector<nmr::NodePtr> out;
  out.reserve(nodes.size());
  for (auto * node : nodes) {
    out.emplace_back(node);
  }
  return out;
}

nmr::TickContext at(double t) { return nmr::TickContext{t, 0}; }

constexpr auto SUCCESS = nmr::TickStatus::SUCCESS;
constexpr auto RUNNING = nmr::TickStatus::RUNNING;
constexpr auto FAILURE = nmr::TickStatus::FAILURE;
}  // namespace

// ---------------------------------------------------------------------------
// 基础
// ---------------------------------------------------------------------------
TEST(BtTickStatusTest, NamesAreStable)
{
  EXPECT_STREQ(nmr::to_string(SUCCESS), "SUCCESS");
  EXPECT_STREQ(nmr::to_string(RUNNING), "RUNNING");
  EXPECT_STREQ(nmr::to_string(FAILURE), "FAILURE");
}

TEST(BtFunctionNodeTest, EmptyBodyThrows)
{
  // 返回 void 的动作体等于"跑完就算成功"，这里连空函数都不接受。
  EXPECT_THROW(nmr::FunctionNode("f", nullptr), std::invalid_argument);
}

TEST(BtFunctionNodeTest, BodyDrivesStatus)
{
  nmr::Blackboard bb;
  nmr::FunctionNode node("f", [](nmr::Blackboard &, const nmr::TickContext &) { return RUNNING; });
  EXPECT_EQ(node.tick(bb, at(0.0)), RUNNING);
}

TEST(BtConditionTest, NeverReturnsRunning)
{
  nmr::Blackboard bb;
  bool value = false;
  nmr::Condition node("c", [&value](const nmr::Blackboard &, const nmr::TickContext &) {
    return value;
  });

  // 条件若可能 RUNNING，"等待条件成立"就会变成一个既不动作也不报失败的洞。
  EXPECT_EQ(node.tick(bb, at(0.0)), FAILURE);
  EXPECT_EQ(node.last_reason(), "CONDITION_FALSE");

  value = true;
  EXPECT_EQ(node.tick(bb, at(0.0)), SUCCESS);
  EXPECT_TRUE(node.last_reason().empty()) << "成功后必须清掉上次的原因码";
}

TEST(BtConditionTest, CustomReasonIsReported)
{
  nmr::Blackboard bb;
  nmr::Condition node("c", [](const nmr::Blackboard &, const nmr::TickContext &) { return false; });
  node.with_reason("NO_FACTS");
  EXPECT_EQ(node.tick(bb, at(0.0)), FAILURE);
  EXPECT_EQ(node.last_reason(), "NO_FACTS");
}

TEST(BtCompositeTest, EmptyChildrenThrows)
{
  EXPECT_THROW(nmr::Sequence("s", {}), std::invalid_argument);
  EXPECT_THROW(nmr::ReactiveSequence("s", {}), std::invalid_argument);
  EXPECT_THROW(nmr::Selector("s", {}), std::invalid_argument);
  EXPECT_THROW(nmr::ReactiveSelector("s", {}), std::invalid_argument);
}

// ---------------------------------------------------------------------------
// Sequence（有记忆）
// ---------------------------------------------------------------------------
TEST(BtSequenceTest, KeepsProgressAcrossTicks)
{
  nmr::Blackboard bb;
  auto * a = new ScriptedLeaf("a", {RUNNING, SUCCESS});
  auto * b = new ScriptedLeaf("b", {SUCCESS});
  nmr::Sequence seq("seq", kids({a, b}));

  EXPECT_EQ(seq.tick(bb, at(0.0)), RUNNING);  // a 还在跑
  EXPECT_EQ(b->ticks, 0) << "有记忆的 Sequence 不该提前 tick 后面的子节点";

  EXPECT_EQ(seq.tick(bb, at(1.0)), SUCCESS);  // a 完成 -> b 完成
  EXPECT_EQ(a->ticks, 2);
  EXPECT_EQ(b->ticks, 1);
}

TEST(BtSequenceTest, FailureHaltsAllChildrenAndResetsProgress)
{
  nmr::Blackboard bb;
  auto * a = new ScriptedLeaf("a", {SUCCESS});
  auto * b = new ScriptedLeaf("b", {FAILURE});
  nmr::Sequence seq("seq", kids({a, b}));

  EXPECT_EQ(seq.tick(bb, at(0.0)), FAILURE);
  // 失败时把整条子序列都停掉，并把进度归零。
  // 归零让 `Retry(Sequence)` 的语义是"这组步骤从头再来"，而不是"卡在失败那一步反复试"。
  EXPECT_EQ(a->halts, 1);
  EXPECT_EQ(b->halts, 1);
  EXPECT_EQ(seq.index(), 0u);
}

TEST(BtSequenceTest, SuccessResetsProgress)
{
  nmr::Blackboard bb;
  auto * a = new ScriptedLeaf("a", {SUCCESS});
  nmr::Sequence seq("seq", kids({a}));
  EXPECT_EQ(seq.tick(bb, at(0.0)), SUCCESS);
  EXPECT_EQ(seq.index(), 0u);
  // 再来一轮会重新 tick 子节点：这是"重新执行一遍"，不是"接着上次"。
  EXPECT_EQ(seq.tick(bb, at(1.0)), SUCCESS);
  EXPECT_EQ(a->ticks, 2);
}

// ---------------------------------------------------------------------------
// ReactiveSequence（无记忆）：前置条件每 tick 复核
// ---------------------------------------------------------------------------
TEST(BtReactiveSequenceTest, PreconditionFailureHaltsRunningTail)
{
  nmr::Blackboard bb;

  bool precondition = true;
  auto pre = std::make_unique<nmr::Condition>(
    "gate", [&precondition](const nmr::Blackboard &, const nmr::TickContext &) {
      return precondition;
    });
  // 第 0 个是每 tick 复核的条件，第 1 个是永远 RUNNING 的步骤。
  auto * step = new ScriptedLeaf("step", {RUNNING});
  std::vector<nmr::NodePtr> children;
  children.push_back(std::move(pre));
  children.emplace_back(step);
  nmr::ReactiveSequence seq("mission", std::move(children));

  EXPECT_EQ(seq.tick(bb, at(0.0)), RUNNING);
  EXPECT_EQ(step->ticks, 1);

  EXPECT_EQ(seq.tick(bb, at(0.5)), RUNNING);
  EXPECT_EQ(step->ticks, 2) << "无记忆 Sequence 每 tick 都要重新 tick 正在跑的步骤";

  // 前置条件变成假（例如塔在动作中途被推倒） -> 立刻放弃正在跑的步骤。
  precondition = false;
  EXPECT_EQ(seq.tick(bb, at(1.0)), FAILURE);
  EXPECT_EQ(step->halts, 1) << "前置条件失败时必须 halt 掉正在跑的后续步骤";
  EXPECT_EQ(step->ticks, 2) << "变成假之后不该再 tick 步骤";
}

TEST(BtReactiveSequenceTest, SwitchesRunningChildAndHaltsPrevious)
{
  nmr::Blackboard bb;
  auto * a = new ScriptedLeaf("a", {SUCCESS, RUNNING});
  auto * b = new ScriptedLeaf("b", {RUNNING});
  nmr::ReactiveSequence seq("rs", kids({a, b}));

  EXPECT_EQ(seq.tick(bb, at(0.0)), RUNNING);  // a 成功 -> b 跑起来
  EXPECT_EQ(b->ticks, 1);

  // 下一次 a 变成 RUNNING，b 不再是当前节点 -> b 必须被 halt。
  EXPECT_EQ(seq.tick(bb, at(1.0)), RUNNING);
  EXPECT_EQ(a->ticks, 2);
  EXPECT_EQ(b->halts, 1);
}

// ---------------------------------------------------------------------------
// ReactiveSelector：抢占
// ---------------------------------------------------------------------------
TEST(BtReactiveSelectorTest, HigherPriorityBranchPreemptsRunningBranch)
{
  nmr::Blackboard bb;

  bool estop = false;
  auto * mission = new ScriptedLeaf("mission", {RUNNING});

  // 安全分支必须是「条件成立 + 持续保持」，不能只是一个条件叶子。
  // 只有条件的话，急停成立那一 tick 根就返回 SUCCESS 了，下一 tick 又回到任务分支 ——
  // 而急停要求的是"解除前每个 tick 都重新要求停"，一次性满足没有意义。
  auto * hold = new ScriptedLeaf("hold", {RUNNING});
  std::vector<nmr::NodePtr> children;
  children.push_back(std::make_unique<nmr::Sequence>(
    "safety",
    kids({new nmr::Condition("estop", [&estop](const nmr::Blackboard &,
                                              const nmr::TickContext &) { return estop; }),
          hold})));
  children.push_back(std::unique_ptr<nmr::Node>(mission));
  nmr::ReactiveSelector root("root", std::move(children));

  // 无急停：mission 跑起来。
  EXPECT_EQ(root.tick(bb, at(0.0)), RUNNING);
  EXPECT_EQ(mission->ticks, 1);

  // 有急停：每 tick 从头评估 -> 安全分支接管，mission 立刻被 halt。
  // 这一条就是"急停能真的停下正在跑的动作"的机制：halt 会一路递归到
  // AsyncActionNode，由它 cancel 在途 goal。
  estop = true;
  EXPECT_EQ(root.tick(bb, at(0.5)), RUNNING);
  EXPECT_EQ(mission->halts, 1) << "高优先级分支接管时必须 halt 掉低优先级分支";
  EXPECT_EQ(mission->ticks, 1) << "被接管之后不应再 tick 低优先级分支";
}

TEST(BtReactiveSelectorTest, LowPriorityDoesNotRunWhileHighPriorityRuns)
{
  nmr::Blackboard bb;
  auto * safe = new ScriptedLeaf("safe", {RUNNING});
  auto * mission = new ScriptedLeaf("mission", {SUCCESS});
  nmr::ReactiveSelector root("root", kids({safe, mission}));

  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(root.tick(bb, at(static_cast<double>(i))), RUNNING);
  }
  EXPECT_EQ(safe->ticks, 5);
  EXPECT_EQ(mission->ticks, 0) << "高优先级分支 RUNNING 时低优先级分支一次都不该被 tick";
}

TEST(BtReactiveSelectorTest, SuccessBranchHaltsPreviouslyRunningSibling)
{
  nmr::Blackboard bb;
  // 第 0 个先 FAILURE 一次，之后 SUCCESS；第 1 个一直 RUNNING。
  // 于是 tick1 选第 1 个，tick2 第 0 个成功 -> 必须 halt 第 1 个，
  // 否则它会在后台继续跑（对异步动作就是"没人管的 goal 还在动"）。
  auto * a = new ScriptedLeaf("a", {FAILURE, SUCCESS});
  auto * b = new ScriptedLeaf("b", {RUNNING});
  nmr::ReactiveSelector root("root", kids({a, b}));

  EXPECT_EQ(root.tick(bb, at(0.0)), RUNNING);
  EXPECT_EQ(b->ticks, 1);
  EXPECT_EQ(root.tick(bb, at(1.0)), SUCCESS);
  EXPECT_EQ(b->halts, 1);
}

TEST(BtSelectorTest, StatefulSelectorResumesRunningChild)
{
  nmr::Blackboard bb;
  auto * a = new ScriptedLeaf("a", {FAILURE});
  auto * b = new ScriptedLeaf("b", {RUNNING});
  nmr::Selector sel("sel", kids({a, b}));

  EXPECT_EQ(sel.tick(bb, at(0.0)), RUNNING);
  EXPECT_EQ(sel.tick(bb, at(1.0)), RUNNING);
  // 有记忆：a 失败过一次并不可怕，可怕的是每次都要重新 tick 一个已知失败的节点。
  EXPECT_EQ(a->ticks, 1);
  EXPECT_EQ(b->ticks, 2);
}

// ---------------------------------------------------------------------------
// Retry
// ---------------------------------------------------------------------------
TEST(BtRetryTest, MaxAttemptsIsTotalAttemptsNotRetries)
{
  nmr::Blackboard bb;
  auto * child = new ScriptedLeaf("child", {FAILURE});
  nmr::Retry retry("retry", nmr::NodePtr(child), 2);

  // 第 1 次：失败，还有次数 -> RUNNING（"正在重试"）
  EXPECT_EQ(retry.tick(bb, at(0.0)), RUNNING);
  EXPECT_EQ(retry.attempts(), 1u);
  EXPECT_EQ(child->halts, 1) << "两次尝试之间必须 halt 子节点，否则有记忆的子节点会接着失败处";

  // 第 2 次：失败，次数用尽 -> FAILURE
  EXPECT_EQ(retry.tick(bb, at(1.0)), FAILURE);
  EXPECT_EQ(retry.attempts(), 2u);
  EXPECT_EQ(retry.last_reason(), "RETRY_EXHAUSTED");

  // 第 3 次：**不再 tick 子节点**。P0 的"第 3 次不再进入恢复分支"就是这一条。
  EXPECT_EQ(retry.tick(bb, at(2.0)), FAILURE);
  EXPECT_EQ(child->ticks, 2) << "耗尽之后不许再 tick 子节点";
}

TEST(BtRetryTest, SuccessResetsAttempts)
{
  nmr::Blackboard bb;
  auto * child = new ScriptedLeaf("child", {FAILURE, SUCCESS, FAILURE});
  nmr::Retry retry("retry", nmr::NodePtr(child), 3);

  EXPECT_EQ(retry.tick(bb, at(0.0)), RUNNING);  // 第 1 次失败
  EXPECT_EQ(retry.tick(bb, at(1.0)), SUCCESS);  // 第 2 次成功
  EXPECT_EQ(retry.attempts(), 0u) << "成功后计数归零，下一轮重新开始";

  EXPECT_EQ(retry.tick(bb, at(2.0)), RUNNING);  // 新一轮第 1 次失败
}

TEST(BtRetryTest, ZeroMaxAttemptsThrows)
{
  // 0 次尝试是"永远不执行"，从来不是本意，只可能是漏填。
  EXPECT_THROW(nmr::Retry("r", std::make_unique<ScriptedLeaf>("c", std::vector<nmr::TickStatus>{}),
                          0),
               std::invalid_argument);
}

TEST(BtRetryTest, HaltResetsAttempts)
{
  nmr::Blackboard bb;
  auto * child = new ScriptedLeaf("child", {FAILURE});
  nmr::Retry retry("retry", nmr::NodePtr(child), 2);

  EXPECT_EQ(retry.tick(bb, at(0.0)), RUNNING);
  EXPECT_EQ(retry.attempts(), 1u);

  retry.halt(bb);
  EXPECT_EQ(retry.attempts(), 0u);
  EXPECT_EQ(retry.tick(bb, at(1.0)), RUNNING) << "halt 之后应该能重新尝试";
}

// ---------------------------------------------------------------------------
// Timeout
// ---------------------------------------------------------------------------
TEST(BtTimeoutTest, FiresWhenBudgetExceeded)
{
  nmr::Blackboard bb;
  auto * child = new ScriptedLeaf("child", {RUNNING});
  nmr::Timeout guard("guard", nmr::NodePtr(child), 1.0);

  EXPECT_EQ(guard.tick(bb, at(0.0)), RUNNING);
  EXPECT_EQ(guard.tick(bb, at(0.9)), RUNNING);
  EXPECT_FALSE(guard.timed_out());

  EXPECT_EQ(guard.tick(bb, at(1.5)), FAILURE);
  EXPECT_TRUE(guard.timed_out());
  EXPECT_EQ(guard.last_reason(), "TIMEOUT");
  EXPECT_EQ(child->halts, 1) << "超时必须 halt 子节点（对异步动作就是 cancel goal）";
}

TEST(BtTimeoutTest, ZeroBudgetNeverRunsChild)
{
  nmr::Blackboard bb;
  auto * child = new ScriptedLeaf("child", {SUCCESS});
  nmr::Timeout guard("guard", nmr::NodePtr(child), 0.0);

  // 预算为 0 表示"完全不许跑"。直接 FAILURE，不给子节点任何一次 tick ——
  // 否则它会在自己第一次 tick 里就产生副作用（提交 goal），而那次副作用已超预算。
  EXPECT_EQ(guard.tick(bb, at(0.0)), FAILURE);
  EXPECT_EQ(child->ticks, 0);
}

TEST(BtTimeoutTest, NegativeBudgetThrows)
{
  EXPECT_THROW(nmr::Timeout("g", std::make_unique<ScriptedLeaf>("c", std::vector<nmr::TickStatus>{}),
                            -1.0),
               std::invalid_argument);
}

TEST(BtTimeoutTest, HaltResetsClock)
{
  nmr::Blackboard bb;
  auto * child = new ScriptedLeaf("child", {RUNNING});
  nmr::Timeout guard("guard", nmr::NodePtr(child), 1.0);

  EXPECT_EQ(guard.tick(bb, at(0.0)), RUNNING);
  guard.halt(bb);
  // 重新进入时计时从新的第一次 tick 开始，不继承上一次的时间。
  EXPECT_EQ(guard.tick(bb, at(100.0)), RUNNING);
  EXPECT_EQ(guard.tick(bb, at(100.5)), RUNNING);
}

// ---------------------------------------------------------------------------
// halt 幂等 & 查找
// ---------------------------------------------------------------------------
TEST(BtNodeTest, HaltPropagatesToAllChildrenEveryTime)
{
  nmr::Blackboard bb;
  auto * leaf = new ScriptedLeaf("leaf", {RUNNING});
  nmr::Sequence seq("seq", kids({leaf}));

  EXPECT_EQ(seq.tick(bb, at(0.0)), RUNNING);
  seq.halt(bb);
  seq.halt(bb);

  // 组合节点的 halt 是**无条件向下传播**的，每次调用都会传播一遍。
  // 因此"halt 幂等"不是组合节点的性质，而是**叶子**的责任：
  // `AsyncActionNode::halt` 用 `in_flight()` 守住，重复调用不会重复 cancel
  // （见 `AsyncActionNodeTest.HaltIsIdempotent`）。
  // 这里把这个分工写成断言，免得以后有人以为在组合层加个标志位就够了。
  EXPECT_EQ(leaf->halts, 2);
}

TEST(BtNodeTest, FindWalksEntireTree)
{
  nmr::Blackboard bb;
  std::vector<nmr::NodePtr> inner;
  inner.push_back(std::make_unique<ScriptedLeaf>("deep", std::vector<nmr::TickStatus>{}));
  std::vector<nmr::NodePtr> outer;
  outer.push_back(std::make_unique<nmr::Sequence>("mid", std::move(inner)));
  nmr::ReactiveSelector root("root", std::move(outer));

  ASSERT_NE(root.find("deep"), nullptr);
  ASSERT_NE(root.find("mid"), nullptr);
  ASSERT_NE(root.find("root"), nullptr);
  EXPECT_EQ(root.find("missing"), nullptr);
  EXPECT_EQ(root.find("deep")->name(), "deep");
}
