// 异步动作节点：三值语义、后验门控、超时、GoalToken 丢弃迟到结果、抢占取消。
//
// 这一组是 P3 的核心。每一条都对应 P0 里点名的一个坑：
//   * "Result=SUCCESS 不算成功"
//   * "后验 UNKNOWN 不能算 SUCCESS"
//   * "拿动作之前的事实验证动作之后的结果"
//   * "超时后迟到的 Result 被当成本次的"
//   * "重试耗尽"
#include <gtest/gtest.h>

#include <limits>

#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

#include "nvwa_br_mission_runner/action_node.hpp"

namespace nmr = nvwa::mission;

namespace
{
class ScriptedTransport final : public nmr::ActionTransport
{
public:
  bool submit(const nmr::ActionRequest &, const nmr::GoalToken & token) override
  {
    if (reject_submit) {
      return false;
    }
    submitted.push_back(token);
    return true;
  }

  void cancel(const nmr::GoalToken & token) override { cancelled.push_back(token); }

  std::optional<nmr::ActionOutcome> poll() override
  {
    if (results.empty()) {
      return std::nullopt;
    }
    nmr::ActionOutcome outcome = results.front();
    results.pop_front();
    return outcome;
  }

  void push(const nmr::GoalToken & token, nmr::ActionResultStatus status,
            std::string message = {})
  {
    nmr::ActionOutcome outcome;
    outcome.token = token;
    outcome.status = status;
    outcome.message = std::move(message);
    results.push_back(outcome);
  }

  bool reject_submit = false;
  std::vector<nmr::GoalToken> submitted;
  std::vector<nmr::GoalToken> cancelled;
  std::deque<nmr::ActionOutcome> results;
};

struct FakePostCheck
{
  nmr::Truth truth = nmr::Truth::UNKNOWN;
  std::string reason;
  bool provide_evidence = true;
  double evidence_observed_at_s = 0.0;
  int calls = 0;

  nmr::PostCheck make()
  {
    return [this](const nmr::Blackboard &, double now_s) {
      ++calls;
      nmr::PostCheckResult result;
      result.truth = truth;
      result.reason = reason;
      if (provide_evidence) {
        result.evidence.observed_at_s =
          evidence_observed_at_s > 0.0 ? evidence_observed_at_s : now_s;
        result.evidence.received_s = now_s;
      }
      return result;
    };
  }
};

nmr::ActionRequest align_request()
{
  nmr::ActionRequest request;
  request.kind = "ALIGN";
  request.target_id = "l1_public_1";
  request.goal_timeout_s = 4.0;
  return request;
}

nmr::ActionBudget budget(double timeout_s = 2.0, double post_window_s = 0.5)
{
  nmr::ActionBudget b;
  b.timeout_s = timeout_s;
  b.post_check_window_s = post_window_s;
  return b;
}

nmr::TickContext at(double t) { return nmr::TickContext{t, 0}; }

constexpr auto SUCCESS = nmr::TickStatus::SUCCESS;
constexpr auto RUNNING = nmr::TickStatus::RUNNING;
constexpr auto FAILURE = nmr::TickStatus::FAILURE;

void reach_post_check(nmr::AsyncActionNode & node, ScriptedTransport & transport,
                      nmr::Blackboard & bb)
{
  EXPECT_EQ(node.tick(bb, at(0.0)), RUNNING);
  ASSERT_EQ(transport.submitted.size(), 1u);
  transport.push(transport.submitted.front(), nmr::ActionResultStatus::SUCCESS);
  EXPECT_EQ(node.tick(bb, at(0.1)), RUNNING);
  EXPECT_EQ(node.phase(), nmr::AsyncActionNode::Phase::AWAIT_POST_CHECK);
}
}  // namespace

// ---------------------------------------------------------------------------
// 构造期强制
// ---------------------------------------------------------------------------
TEST(AsyncActionNodeTest, PostCheckIsMandatory)
{
  auto transport = std::make_shared<ScriptedTransport>();
  // 没有后验判据的动作在设计上无法构造。
  // 这一条就是"用固定虚拟耗时宣布成功"写不出来的原因：连节点都建不出来。
  EXPECT_THROW(nmr::AsyncActionNode("a", align_request(), nullptr, budget(), transport),
               std::invalid_argument);
}

TEST(AsyncActionNodeTest, ZeroActionTimeoutThrows)
{
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  // timeout_s <= 0 意味着"立刻超时"，从来不是本意，只可能是漏填。
  EXPECT_THROW(
    nmr::AsyncActionNode("a", align_request(), post.make(), budget(0.0, 0.5), transport),
    std::invalid_argument);
}

TEST(AsyncActionNodeTest, NullTransportThrows)
{
  FakePostCheck post;
  EXPECT_THROW(nmr::AsyncActionNode("a", align_request(), post.make(), budget(), nullptr),
               std::invalid_argument);
}

TEST(AsyncActionNodeTest, NoDurationParameterExists)
{
  // 这条用例是"编译期意图"的文档化断言：ActionBudget 里只有超时与后验窗口，
  // 没有 duration 字段。若将来有人加了 `duration_s`，这里会失败并提醒他看注释。
  nmr::ActionBudget b;
  b.timeout_s = 1.0;
  b.post_check_window_s = 0.5;
  b.end_reserve_s = 2.0;
  EXPECT_DOUBLE_EQ(b.total_s(), 3.5);
  EXPECT_EQ(sizeof(nmr::ActionBudget), 3 * sizeof(double))
    << "ActionBudget 只允许 timeout/post_check_window/end_reserve 三项；"
       "加 duration 就等于允许「到时间就成功」";
}

// ---------------------------------------------------------------------------
// 唯一允许的 SUCCESS 路径
// ---------------------------------------------------------------------------
TEST(AsyncActionNodeTest, SuccessRequiresResultAndPostCheck)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(), transport);

  EXPECT_EQ(node.tick(bb, at(0.0)), RUNNING);
  EXPECT_EQ(node.phase(), nmr::AsyncActionNode::Phase::AWAIT_RESULT);
  EXPECT_TRUE(node.in_flight());

  // Result=SUCCESS —— 到这里**还不是**成功。
  transport->push(transport->submitted.front(), nmr::ActionResultStatus::SUCCESS);
  EXPECT_EQ(node.tick(bb, at(0.1)), RUNNING) << "Result=SUCCESS 之后必须等后验，不能直接 SUCCESS";
  EXPECT_EQ(node.phase(), nmr::AsyncActionNode::Phase::AWAIT_POST_CHECK);

  // 后验事实合格 -> 这时才 SUCCESS。
  post.truth = nmr::Truth::TRUE;
  EXPECT_EQ(node.tick(bb, at(0.2)), SUCCESS);
  EXPECT_EQ(node.failure(), nmr::ActionFailure::NONE);
  EXPECT_FALSE(node.in_flight());
}

// ---------------------------------------------------------------------------
// 后验 UNKNOWN 不是 SUCCESS
// ---------------------------------------------------------------------------
TEST(AsyncActionNodeTest, PostCheckUnknownIsNeverSuccess)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  post.truth = nmr::Truth::UNKNOWN;
  post.reason = "ALIGNMENT_NOT_PRECISE";
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(), transport);

  reach_post_check(node, *transport, bb);

  // 窗口内一直是 UNKNOWN：每个 tick 都是 RUNNING，绝不 SUCCESS。
  EXPECT_EQ(node.tick(bb, at(0.2)), RUNNING);
  EXPECT_EQ(node.tick(bb, at(0.4)), RUNNING);

  // 窗口（0.5s，从 0.1 起算 -> 0.6）到期：UNOBSERVABLE，不是 SUCCESS。
  EXPECT_EQ(node.tick(bb, at(0.7)), FAILURE);
  EXPECT_EQ(node.failure(), nmr::ActionFailure::UNOBSERVABLE);
  EXPECT_GT(post.calls, 0);
}

TEST(AsyncActionNodeTest, PostCheckFalseIsImmediateRejection)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  post.truth = nmr::Truth::FALSE;
  post.reason = "CENTER_OFFSET_18MM";
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(), transport);

  reach_post_check(node, *transport, bb);

  // 看清了但不合格 -> 立刻失败，不必等窗口结束。
  EXPECT_EQ(node.tick(bb, at(0.2)), FAILURE);
  EXPECT_EQ(node.failure(), nmr::ActionFailure::POST_CHECK_REJECTED);
  EXPECT_EQ(node.detail(), "CENTER_OFFSET_18MM");
}

// ---------------------------------------------------------------------------
// 后验事实没到 / 到的是旧事实
// ---------------------------------------------------------------------------
TEST(AsyncActionNodeTest, NoEvidenceInWindowIsPostCheckTimeout)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  post.provide_evidence = false;  // 后验事实根本没到（扫描没回来）
  post.reason = "NO_ALIGNMENT_FACT";
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(), transport);

  reach_post_check(node, *transport, bb);
  EXPECT_EQ(node.tick(bb, at(0.7)), FAILURE);
  // 与 UNOBSERVABLE 区别开：这里是"事实没到"（查扫描链路），
  // 那里是"事实到了但看不清"（换视角）。合并会误导现场处置。
  EXPECT_EQ(node.failure(), nmr::ActionFailure::POST_CHECK_TIMEOUT);
}

TEST(AsyncActionNodeTest, EvidenceOlderThanSubmissionIsRejected)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  post.truth = nmr::Truth::TRUE;
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(), transport);

  // 提交发生在 t = 10.0
  EXPECT_EQ(node.tick(bb, at(10.0)), RUNNING);
  transport->push(transport->submitted.front(), nmr::ActionResultStatus::SUCCESS);
  EXPECT_EQ(node.tick(bb, at(10.1)), RUNNING);

  // 后验拿到的是一条 t = 9.0 的事实 —— 那是**动作之前**的世界。
  // P0 §4.7 点名的坑：只等"world_state 有值"就等于永远验证放置之前的状态。
  post.evidence_observed_at_s = 9.0;
  EXPECT_EQ(node.tick(bb, at(10.2)), RUNNING) << "旧证据不能被当成本次动作的后验";
  EXPECT_EQ(node.last_reason(), "POST_CHECK_STALE");

  // 到窗口结束仍是旧证据 -> POST_CHECK_STALE（而不是 SUCCESS，也不是 TIMEOUT）
  EXPECT_EQ(node.tick(bb, at(10.7)), FAILURE);
  EXPECT_EQ(node.failure(), nmr::ActionFailure::POST_CHECK_STALE);
}

// ---------------------------------------------------------------------------
// 服务端返回非 SUCCESS
// ---------------------------------------------------------------------------
TEST(AsyncActionNodeTest, ServerFailureMapsToSpecificReason)
{
  struct Case
  {
    nmr::ActionResultStatus status;
    nmr::ActionFailure expected;
  };
  const Case cases[] = {
    {nmr::ActionResultStatus::TIMEOUT, nmr::ActionFailure::RESULT_TIMEOUT_SERVER},
    {nmr::ActionResultStatus::UNOBSERVABLE, nmr::ActionFailure::RESULT_UNOBSERVABLE},
    {nmr::ActionResultStatus::COLLISION_RISK, nmr::ActionFailure::RESULT_COLLISION_RISK},
    {nmr::ActionResultStatus::TF_UNAVAILABLE, nmr::ActionFailure::RESULT_TF_UNAVAILABLE},
    {nmr::ActionResultStatus::PREEMPTED, nmr::ActionFailure::RESULT_PREEMPTED},
  };

  for (const auto & c : cases) {
    nmr::Blackboard bb;
    auto transport = std::make_shared<ScriptedTransport>();
    FakePostCheck post;
    post.truth = nmr::Truth::TRUE;  // 即使后验会合格，服务端说失败就是失败
    nmr::AsyncActionNode node("align", align_request(), post.make(), budget(), transport);

    EXPECT_EQ(node.tick(bb, at(0.0)), RUNNING);
    transport->push(transport->submitted.front(), c.status, "server said no");
    EXPECT_EQ(node.tick(bb, at(0.1)), FAILURE);
    EXPECT_EQ(node.failure(), c.expected);
    EXPECT_EQ(node.detail(), "server said no");
    // 服务端失败不需要后验：不该白等一个窗口。
    EXPECT_EQ(post.calls, 0) << "Result 非 SUCCESS 时不该调用后验判据";
  }
}

TEST(AsyncActionNodeTest, SubmitRejectedIsReported)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  transport->reject_submit = true;
  FakePostCheck post;
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(), transport);

  EXPECT_EQ(node.tick(bb, at(0.0)), FAILURE);
  EXPECT_EQ(node.failure(), nmr::ActionFailure::SUBMIT_REJECTED);
}

// ---------------------------------------------------------------------------
// 超时与取消
// ---------------------------------------------------------------------------
TEST(AsyncActionNodeTest, ResultTimeoutCancelsGoal)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(1.0, 0.5), transport);

  EXPECT_EQ(node.tick(bb, at(0.0)), RUNNING);
  EXPECT_EQ(node.tick(bb, at(0.9)), RUNNING);
  EXPECT_TRUE(transport->cancelled.empty()) << "还没超时就不该取消";

  EXPECT_EQ(node.tick(bb, at(1.0)), FAILURE);
  EXPECT_EQ(node.failure(), nmr::ActionFailure::RESULT_TIMEOUT);
  // 超时后必须真的 cancel：否则"任务层放弃了但车还在动"。
  ASSERT_EQ(transport->cancelled.size(), 1u);
  EXPECT_EQ(node.cancels_sent(), 1u);
  EXPECT_EQ(transport->cancelled.front(), transport->submitted.front());
}

TEST(AsyncActionNodeTest, HaltCancelsInflightGoal)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(), transport);

  EXPECT_EQ(node.tick(bb, at(0.0)), RUNNING);
  ASSERT_TRUE(node.in_flight());

  // 这是"急停能停下正在跑的动作"的最终落点：
  // 根选择器抢占 -> 任务子树被 halt -> 一路递归到这个节点 -> cancel goal。
  node.halt(bb);
  EXPECT_FALSE(node.in_flight());
  EXPECT_EQ(node.failure(), nmr::ActionFailure::CANCELLED);
  ASSERT_EQ(transport->cancelled.size(), 1u);
  EXPECT_EQ(transport->cancelled.front(), transport->submitted.front());
}

TEST(AsyncActionNodeTest, HaltIsIdempotent)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(), transport);

  node.tick(bb, at(0.0));
  node.halt(bb);
  node.halt(bb);
  EXPECT_EQ(transport->cancelled.size(), 1u) << "重复 halt 不该重复 cancel";
}

TEST(AsyncActionNodeTest, ReRunAfterHaltStartsFreshGoal)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  post.truth = nmr::Truth::TRUE;
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(), transport);

  EXPECT_EQ(node.tick(bb, at(0.0)), RUNNING);
  const std::uint64_t first_generation = node.generation();
  node.halt(bb);

  EXPECT_EQ(node.tick(bb, at(1.0)), RUNNING);
  EXPECT_GT(node.generation(), first_generation) << "重新进入必须是新的 token";
  EXPECT_EQ(transport->submitted.size(), 2u);
}

// ---------------------------------------------------------------------------
// GoalToken：丢弃迟到结果
// ---------------------------------------------------------------------------
TEST(AsyncActionNodeTest, LateResultFromPreviousGenerationIsDropped)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  post.truth = nmr::Truth::UNKNOWN;
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(1.0, 0.5), transport);

  // 第一代：提交后超时。
  EXPECT_EQ(node.tick(bb, at(0.0)), RUNNING);
  const nmr::GoalToken stale_token = transport->submitted.front();
  EXPECT_EQ(node.tick(bb, at(1.0)), FAILURE);
  EXPECT_EQ(node.failure(), nmr::ActionFailure::RESULT_TIMEOUT);

  // 结论作出后节点**保持**结论，直到父节点 halt 它。
  //
  // 这个"保持"是 `ReactiveSequence` 能工作的前提：无记忆序列每 tick 都从头 tick
  // 子节点，如果结论一返回就回到 IDLE，那么每个 tick 都会重新提交一次 goal。
  // 重试由父节点（Retry 会 halt 子节点）或树重新进入（halt 整棵子树）驱动。
  EXPECT_EQ(node.tick(bb, at(1.5)), FAILURE) << "未 halt 前不应自行重开";
  EXPECT_EQ(transport->submitted.size(), 1u);

  // 第二代：父节点 halt 后重新进入，提交新 goal。
  node.halt(bb);
  EXPECT_EQ(node.tick(bb, at(2.0)), RUNNING);
  ASSERT_EQ(transport->submitted.size(), 2u);
  const nmr::GoalToken fresh_token = transport->submitted.back();
  EXPECT_NE(stale_token, fresh_token);

  // 第一代的 Result 现在才到达（典型：超时后服务端才做完）。
  // 它**绝不能被**当成本次动作的结果。
  transport->push(stale_token, nmr::ActionResultStatus::SUCCESS);
  EXPECT_EQ(node.tick(bb, at(2.1)), RUNNING)
    << "迟到的旧结果不能推进当前动作";
  EXPECT_EQ(node.phase(), nmr::AsyncActionNode::Phase::AWAIT_RESULT);
  EXPECT_EQ(node.stale_results_dropped(), 1u);
  EXPECT_EQ(node.results_received(), 0u);

  // 第二代自己的结果才被接受。
  transport->push(fresh_token, nmr::ActionResultStatus::SUCCESS);
  EXPECT_EQ(node.tick(bb, at(2.2)), RUNNING);
  EXPECT_EQ(node.phase(), nmr::AsyncActionNode::Phase::AWAIT_POST_CHECK);
  EXPECT_EQ(node.results_received(), 1u);
}

TEST(GoalTokenTest, ValidityAndEquality)
{
  nmr::GoalToken none;
  EXPECT_FALSE(none.valid());

  nmr::GoalToken a{1, "align"};
  EXPECT_TRUE(a.valid());
  EXPECT_EQ(a, (nmr::GoalToken{1, "align"}));
  // generation 相同但 owner 不同也算不同：不同节点各自发起，不能互相吃结果。
  EXPECT_NE(a, (nmr::GoalToken{1, "place"}));
  EXPECT_NE(a, (nmr::GoalToken{2, "align"}));
  EXPECT_EQ(nmr::to_string(a), "align#1");
}

TEST(AsyncActionNodeTest, ConclusionIsStickyUntilHalt)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  post.truth = nmr::Truth::TRUE;
  nmr::AsyncActionNode node("align", align_request(), post.make(), budget(), transport);

  reach_post_check(node, *transport, bb);
  EXPECT_EQ(node.tick(bb, at(0.2)), SUCCESS);

  // 重复 tick 一直返回 SUCCESS 且不重新提交 —— 无记忆序列每 tick 都会 tick 它。
  for (int i = 0; i < 5; ++i) {
    EXPECT_EQ(node.tick(bb, at(0.3 + 0.1 * i)), SUCCESS);
  }
  EXPECT_EQ(transport->submitted.size(), 1u);

  // 只有 halt 才让它可以重新开始。
  node.halt(bb);
  EXPECT_EQ(node.phase(), nmr::AsyncActionNode::Phase::IDLE);
  EXPECT_EQ(node.tick(bb, at(5.0)), RUNNING);
  EXPECT_EQ(transport->submitted.size(), 2u);
}

TEST(AsyncActionNodeTest, GenerationsAreGloballyUnique)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  post.truth = nmr::Truth::UNKNOWN;

  nmr::AsyncActionNode a("a", align_request(), post.make(), budget(), transport);
  nmr::AsyncActionNode b("b", align_request(), post.make(), budget(), transport);
  a.tick(bb, at(0.0));
  b.tick(bb, at(0.0));

  // 两个节点各自从 1 开始计数的话，a 的迟到结果可能"碰巧"匹配 b 的 generation。
  EXPECT_NE(a.generation(), b.generation());
}

// ---------------------------------------------------------------------------
// 完成后不再重复提交
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// 与树的组合：抢占真的会 cancel
// ---------------------------------------------------------------------------
TEST(AsyncActionNodeTest, ReactiveSelectorPreemptionCancelsGoal)
{
  nmr::Blackboard bb;
  auto transport = std::make_shared<ScriptedTransport>();
  FakePostCheck post;
  post.truth = nmr::Truth::UNKNOWN;

  auto action = std::make_unique<nmr::AsyncActionNode>(
    "align", align_request(), post.make(), budget(), transport);
  auto * action_raw = action.get();

  bool estop = false;
  std::vector<nmr::NodePtr> safe_children;
  safe_children.push_back(std::make_unique<nmr::Condition>(
    "estop", [&estop](const nmr::Blackboard &, const nmr::TickContext &) { return estop; }));
  // 安全分支：条件成立后持续 RUNNING（"持续保持"而不是"一次性执行"）。
  safe_children.push_back(std::make_unique<nmr::FunctionNode>(
    "hold", [](nmr::Blackboard &, const nmr::TickContext &) { return RUNNING; }));

  std::vector<nmr::NodePtr> root_children;
  root_children.push_back(
    std::make_unique<nmr::Sequence>("safety", std::move(safe_children)));
  std::vector<nmr::NodePtr> mission_children;
  mission_children.push_back(std::move(action));
  root_children.push_back(
    std::make_unique<nmr::Sequence>("mission", std::move(mission_children)));

  nmr::ReactiveSelector root("root", std::move(root_children));

  EXPECT_EQ(root.tick(bb, at(0.0)), RUNNING);
  ASSERT_TRUE(action_raw->in_flight());
  EXPECT_TRUE(transport->cancelled.empty());

  // 急停 —— 安全分支接管，任务分支被 halt，在途 goal 被 cancel。
  estop = true;
  EXPECT_EQ(root.tick(bb, at(0.1)), RUNNING);
  EXPECT_FALSE(action_raw->in_flight());
  ASSERT_EQ(transport->cancelled.size(), 1u)
    << "急停必须真的 cancel 掉在途 goal，而不只是把状态标成失败";
  EXPECT_EQ(transport->cancelled.front(), transport->submitted.front());
}

TEST(ActionRouteKind, UnsupportedKindsAreRejectedNotDefaulted)
{
  using nvwa::mission::ActionRoute;
  using nvwa::mission::route_for_kind;

  // 两个合法值
  EXPECT_EQ(route_for_kind("PLACE_LAYER"), ActionRoute::PLACE);
  EXPECT_EQ(route_for_kind("ALIGN"), ActionRoute::ALIGN);

  // 拼写错误：任何一个字母错位都不得默认成对位
  EXPECT_EQ(route_for_kind("PLAC_LAYER"), ActionRoute::UNSUPPORTED);
  EXPECT_EQ(route_for_kind("PLACE_LAYERS"), ActionRoute::UNSUPPORTED);
  EXPECT_EQ(route_for_kind("place_layer"), ActionRoute::UNSUPPORTED);
  EXPECT_EQ(route_for_kind("ALIGN "), ActionRoute::UNSUPPORTED);
  EXPECT_EQ(route_for_kind("ALIN"), ActionRoute::UNSUPPORTED);

  // 文档里提到但本传输层没有实现的动作
  EXPECT_EQ(route_for_kind("NAVIGATE"), ActionRoute::UNSUPPORTED);

  // 空串与纯空白（消息污染 / 未初始化字段）
  EXPECT_EQ(route_for_kind(""), ActionRoute::UNSUPPORTED);
  EXPECT_EQ(route_for_kind("   "), ActionRoute::UNSUPPORTED);
}

TEST(ActionRequestValidation, DangerousGoalsAreRejectedBeforeSending)
{
  using nvwa::mission::validate_action_request;

  auto base = [] {
    nvwa::mission::ActionRequest r;
    r.kind = "ALIGN";
    r.target_id = "t1";
    r.layer = 0;
    r.target_pose[0] = 0.5;
    r.target_pose[1] = 0.2;
    r.target_pose[2] = 0.1;
    r.tolerances[0] = 0.010;
    r.tolerances[1] = 0.010;
    r.tolerances[2] = 0.05;
    r.goal_timeout_s = 4.0;
    r.frame_id = "base_link";
    return r;
  };

  // 两类合法请求
  EXPECT_EQ(validate_action_request(base()), std::string(""));
  auto place = base();
  place.kind = "PLACE_LAYER";
  place.layer = 2;
  EXPECT_EQ(validate_action_request(place), std::string(""));

  // 坐标系：消息里没有 frame 字段，服务端只能按 base_link 解释。
  auto wrong_frame = base();
  wrong_frame.frame_id = "map";
  EXPECT_EQ(validate_action_request(wrong_frame), std::string("FRAME_UNSUPPORTED: map"));

  // NaN 位姿 -> 未定义的移动
  auto nan_pose = base();
  nan_pose.target_pose[1] = std::nan("");
  EXPECT_EQ(validate_action_request(nan_pose), std::string("NONFINITE_POSE"));

  // NaN 容差会让"是否到位"恒为 false -> 永远在动的车
  auto nan_tol = base();
  nan_tol.tolerances[2] = std::nan("");
  EXPECT_EQ(validate_action_request(nan_tol), std::string("NONFINITE_TOLERANCE"));

  // 零/负容差同样不可能到位
  auto zero_tol = base();
  zero_tol.tolerances[0] = 0.0;
  EXPECT_EQ(validate_action_request(zero_tol), std::string("NONPOSITIVE_TOLERANCE"));

  // 超时：0 / 无穷 / 过大 都等于"车一直动"
  auto zero_timeout = base();
  zero_timeout.goal_timeout_s = 0.0;
  EXPECT_EQ(validate_action_request(zero_timeout), std::string("INVALID_TIMEOUT"));

  auto inf_timeout = base();
  inf_timeout.goal_timeout_s = std::numeric_limits<double>::infinity();
  EXPECT_EQ(validate_action_request(inf_timeout), std::string("INVALID_TIMEOUT"));

  auto long_timeout = base();
  long_timeout.goal_timeout_s = 100.0;
  EXPECT_EQ(validate_action_request(long_timeout), std::string("TIMEOUT_TOO_LARGE"));

  // 层号：只有放置动作用 layer，且 0/1/2 以外无意义
  auto bad_layer = place;
  bad_layer.layer = 3;
  EXPECT_EQ(validate_action_request(bad_layer), std::string("INVALID_LAYER"));

  // 放置动作必须有塔位
  auto no_target = place;
  no_target.target_id.clear();
  EXPECT_EQ(validate_action_request(no_target), std::string("EMPTY_TARGET_ID"));

  // 未知 kind 优先报（与 route_for_kind 一致）
  auto unknown = base();
  unknown.kind = "PLAC_LAYER";
  EXPECT_EQ(
    validate_action_request(unknown), std::string("UNSUPPORTED_ACTION_KIND: PLAC_LAYER"));
}
