// 传输层 vs mock Action server：真实 rclcpp_action 上的端到端验证。
//
// 纯 C++ 层（test_bt / test_action_node / test_mission_tree）覆盖了全部判定逻辑，
// 这一组只补它们覆盖不到的东西：
//   * ActionRequest/GoalToken -> 真实 goal 的字段搬运是否正确；
//   * rclcpp_action 的四种 ResultCode（SUCCEEDED/CANCELED/ABORTED/拒绝）到
//     `ActionResultStatus` 的映射；
//   * cancel 是否真的发出了 rclcpp_action 的取消请求；
//   * `AsyncActionNode` 接上真实 action 之后，"Result=SUCCESS 但后验 UNKNOWN"
//     仍然**不是** SUCCESS。
//
// 没有这一组，前三组可以在"话题名写错、字段搬错、cancel 根本没发出去"的
// 情况下全绿。
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <atomic>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "nvwa_br_mission_runner/mock_actions.hpp"
#include "nvwa_br_mission_runner/ros_transport.hpp"

namespace nmr = nvwa::mission;

namespace
{
class RosFixture : public ::testing::Environment
{
public:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  void TearDown() override
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

[[maybe_unused]] const auto * g_ros_env = ::testing::AddGlobalTestEnvironment(new RosFixture());

constexpr auto kWait = std::chrono::milliseconds(4000);

template <typename Predicate>
bool spin_until(rclcpp::executors::SingleThreadedExecutor & executor,
                std::chrono::milliseconds timeout, Predicate predicate)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    executor.spin_some(std::chrono::milliseconds(10));
    if (predicate()) {
      return true;
    }
  }
  executor.spin_some(std::chrono::milliseconds(10));
  return predicate();
}

std::string unique_suffix()
{
  static std::atomic<unsigned> counter{0};
  return std::to_string(counter.fetch_add(1));
}

struct Harness
{
  explicit Harness(nmr::MockActions::Behaviour behaviour)
  : suffix(unique_suffix()),
    client_node(std::make_shared<rclcpp::Node>("ros_transport_client_" + suffix)),
    align_name("/test_" + suffix + "/align_to_target"),
    place_name("/test_" + suffix + "/place_layer"),
    mock(std::make_shared<nmr::MockActions>(behaviour, "mock_actions_" + suffix, align_name,
                                            place_name))
  {
    transport = std::make_shared<nmr::RosActionTransport>(*client_node, align_name, place_name);
    started_at_ = std::chrono::steady_clock::now();
    executor.add_node(client_node);
    executor.add_node(mock);
  }

  double wall_elapsed() const
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - started_at_).count();
  }

  bool wait_ready() { return transport->wait_for_servers(kWait); }

  std::optional<nmr::ActionOutcome> next_outcome(std::chrono::milliseconds timeout = kWait)
  {
    std::optional<nmr::ActionOutcome> got;
    spin_until(executor, timeout, [&] {
      got = transport->poll();
      return got.has_value();
    });
    return got;
  }

  std::string suffix;
  std::shared_ptr<rclcpp::Node> client_node;
  std::string align_name;
  std::string place_name;
  std::shared_ptr<nmr::MockActions> mock;
  std::shared_ptr<nmr::RosActionTransport> transport;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::chrono::steady_clock::time_point started_at_{};
};

nmr::ActionRequest align_request()
{
  nmr::ActionRequest request;
  request.kind = "ALIGN";
  request.target_id = "l1_public_1";
  request.target_pose[0] = 0.42;
  request.target_pose[1] = -0.13;
  request.target_pose[2] = 0.05;
  request.tolerances[0] = 0.010;
  request.tolerances[1] = 0.010;
  request.tolerances[2] = 0.040;
  request.goal_timeout_s = 3.0;
  return request;
}

nmr::GoalToken token(std::uint64_t generation, std::string owner = "test")
{
  return nmr::GoalToken{generation, std::move(owner)};
}
}  // namespace

// ---------------------------------------------------------------------------
// server 可用性
// ---------------------------------------------------------------------------
TEST(RosTransportTest, SubmitFailsWithoutServer)
{
  auto node = std::make_shared<rclcpp::Node>("ros_transport_no_server");
  nmr::RosActionTransport transport(*node);

  // 没有 server 时 `submit` 必须返回 false，而不是"发出去了然后永远等"。
  // 前者立刻让动作节点报 SUBMIT_REJECTED，后者会白等一个完整超时。
  EXPECT_FALSE(transport.servers_ready());
  EXPECT_FALSE(transport.submit(align_request(), token(1)));
  EXPECT_EQ(transport.rejected_goals(), 1u);
  // 没发出去就不该留在在途表里。
  EXPECT_EQ(transport.in_flight(), 0u);
}

// ---------------------------------------------------------------------------
// 结果映射
// ---------------------------------------------------------------------------
TEST(RosTransportTest, SucceedingServerYieldsSuccessOutcome)
{
  Harness h({nmr::MockActions::Mode::SUCCEED, 0.02});
  ASSERT_TRUE(h.wait_ready()) << "mock server 没有上线";
  ASSERT_TRUE(h.transport->submit(align_request(), token(1)));

  const auto outcome = h.next_outcome();
  ASSERT_TRUE(outcome.has_value()) << "没有收到任何结果";
  EXPECT_EQ(outcome->status, nmr::ActionResultStatus::SUCCESS);
  EXPECT_EQ(outcome->token, token(1));
  EXPECT_EQ(h.mock->goals_accepted(), 1u);
  EXPECT_EQ(h.transport->in_flight(), 0u);
}

TEST(RosTransportTest, BusinessFailureKeepsProtocolStatus)
{
  // FAIL 模式：ResultCode 是 SUCCEEDED，业务 status 非 0。
  // 这是真实系统里最常见的失败形态，传输层必须**保留** status 而不是笼统报错。
  nmr::MockActions::Behaviour behaviour{nmr::MockActions::Mode::FAIL, 0.02};
  behaviour.fail_status = static_cast<std::uint8_t>(nmr::ActionResultStatus::COLLISION_RISK);
  Harness h(behaviour);
  ASSERT_TRUE(h.wait_ready()) << "mock server 没有上线";
  ASSERT_TRUE(h.transport->submit(align_request(), token(1)));

  const auto outcome = h.next_outcome();
  ASSERT_TRUE(outcome.has_value());
  EXPECT_EQ(outcome->status, nmr::ActionResultStatus::COLLISION_RISK);
  EXPECT_EQ(outcome->message, "mock business failure");
}

TEST(RosTransportTest, AbortedGoalMapsToAbortedNotTimeout)
{
  Harness h({nmr::MockActions::Mode::ABORT, 0.02});
  ASSERT_TRUE(h.wait_ready()) << "mock server 没有上线";
  ASSERT_TRUE(h.transport->submit(align_request(), token(1)));

  const auto outcome = h.next_outcome();
  ASSERT_TRUE(outcome.has_value());
  // ABORTED 不能被映射成 TIMEOUT：一个是"服务端主动中止"，
  // 一个是"到点没回"，现场处置完全不同。
  EXPECT_EQ(outcome->status, nmr::ActionResultStatus::ABORTED);
}

TEST(RosTransportTest, RejectedGoalMapsToGoalRejected)
{
  Harness h({nmr::MockActions::Mode::REJECT, 0.02});
  ASSERT_TRUE(h.wait_ready()) << "mock server 没有上线";
  ASSERT_TRUE(h.transport->submit(align_request(), token(1)))
    << "server 在线，submit 本身应当成功（拒绝发生在服务端）";

  const auto outcome = h.next_outcome();
  ASSERT_TRUE(outcome.has_value());
  EXPECT_EQ(outcome->status, nmr::ActionResultStatus::GOAL_REJECTED);
  EXPECT_EQ(h.mock->goals_rejected(), 1u);
  EXPECT_EQ(h.transport->in_flight(), 0u) << "被拒绝的 goal 不该留在在途表里";
}

// ---------------------------------------------------------------------------
// 取消
// ---------------------------------------------------------------------------
TEST(RosTransportTest, CancelProducesPreempted)
{
  // NO_RESPONSE：goal 永远不回。只有 cancel 能收场。
  Harness h({nmr::MockActions::Mode::NO_RESPONSE, 0.02});
  ASSERT_TRUE(h.wait_ready()) << "mock server 没有上线";
  ASSERT_TRUE(h.transport->submit(align_request(), token(1)));
  EXPECT_EQ(h.transport->in_flight(), 1u);

  // 等到**客户端**拿到 goal handle 再取消。
  // 只等 `goals_accepted()`（服务端接受）是不够的：那时客户端可能还没收到
  // goal 响应，`cancel()` 会因为没有 handle 而静默丢失。
  ASSERT_TRUE(spin_until(h.executor, std::chrono::milliseconds(800),
                         [&] { return h.transport->handles_ready() > 0; }))
    << "没有拿到 goal handle";

  h.transport->cancel(token(1));

  const auto outcome = h.next_outcome();
  ASSERT_TRUE(outcome.has_value()) << "cancel 之后应当收到 PREEMPTED";
  EXPECT_EQ(outcome->status, nmr::ActionResultStatus::PREEMPTED);

  // 服务端的 cancel 处理是异步的，所以再转一会儿才能断言它收到了请求。
  // 断言这一条是为了区分"真的发出了取消"和"客户端自己把 goal 标成取消了"——
  // 后者在现场意味着车还在动，而任务层以为停住了。
  EXPECT_TRUE(spin_until(h.executor, std::chrono::milliseconds(800),
                         [&] { return h.mock->cancels_requested() > 0; }))
    << "cancel 必须真的发到服务端";
}

TEST(RosTransportTest, CancelIgnoredByServerYieldsNoResult)
{
  // honor_cancel=false：服务端拒绝取消，goal 继续挂着。
  // 任务层不能因此认为"已经取消"—— 它只能等自己的 timeout_s。
  nmr::MockActions::Behaviour behaviour{nmr::MockActions::Mode::NO_RESPONSE, 0.02};
  behaviour.honor_cancel = false;
  Harness h(behaviour);
  ASSERT_TRUE(h.wait_ready()) << "mock server 没有上线";
  ASSERT_TRUE(h.transport->submit(align_request(), token(1)));

  ASSERT_TRUE(spin_until(h.executor, std::chrono::milliseconds(800),
                         [&] { return h.transport->handles_ready() > 0; }));
  h.transport->cancel(token(1));

  EXPECT_FALSE(h.next_outcome(std::chrono::milliseconds(600)).has_value())
    << "服务端不认取消，就不该有结果回来";
  EXPECT_EQ(h.transport->in_flight(), 1u) << "在途表应当仍显示这条 goal 在跑";
}

// ---------------------------------------------------------------------------
// 与 AsyncActionNode 的组合
// ---------------------------------------------------------------------------
TEST(RosTransportTest, AsyncNodeSucceedsOnlyAfterPostCheckOnRealAction)
{
  Harness h({nmr::MockActions::Mode::SUCCEED, 0.02});
  ASSERT_TRUE(h.wait_ready()) << "mock server 没有上线";

  nmr::ActionBudget budget;
  budget.timeout_s = 3.0;
  budget.post_check_window_s = 0.5;

  nmr::Truth post_truth = nmr::Truth::UNKNOWN;
  bool post_has_evidence = false;
  double submitted_now = 0.0;

  auto node = std::make_unique<nmr::AsyncActionNode>(
    "align_tower", align_request(),
    [&](const nmr::Blackboard &, double now_s) {
      nmr::PostCheckResult result;
      result.truth = post_truth;
      result.reason = "WAITING_FACT";
      if (post_has_evidence) {
        // 证据时刻必须晚于提交时刻 —— 这条规则在这里同样生效。
        result.evidence.observed_at_s = submitted_now + 0.001;
        result.evidence.received_s = now_s;
      }
      return result;
    },
    budget, h.transport);

  nmr::Blackboard bb;
  nmr::TickContext ctx{0.0, 0};

  ASSERT_EQ(node->tick(bb, ctx), nmr::TickStatus::RUNNING);
  submitted_now = ctx.now_s;

  // 让真实 action 回 Result=SUCCESS。
  bool reached_post_check = spin_until(h.executor, kWait, [&] {
    ctx.now_s = h.wall_elapsed();
    ++ctx.tick_index;
    (void)node->tick(bb, ctx);
    return node->phase() == nmr::AsyncActionNode::Phase::AWAIT_POST_CHECK;
  });
  ASSERT_TRUE(reached_post_check) << "没有进入后验阶段";

  // 关键断言：服务端说 SUCCESS，但后验没有证据 -> 仍是 RUNNING，不是 SUCCESS。
  ctx.now_s = h.wall_elapsed();
  EXPECT_EQ(node->tick(bb, ctx), nmr::TickStatus::RUNNING)
    << "服务端 Result=SUCCESS 不能独自构成成功";

  // 后验事实到达且合格 -> 这时才 SUCCESS。
  post_has_evidence = true;
  post_truth = nmr::Truth::TRUE;
  ctx.now_s = h.wall_elapsed();
  EXPECT_EQ(node->tick(bb, ctx), nmr::TickStatus::SUCCESS);
  EXPECT_EQ(node->failure(), nmr::ActionFailure::NONE);
}

TEST(RosTransportTest, AsyncNodeReportsServerBusinessFailure)
{
  nmr::MockActions::Behaviour behaviour{nmr::MockActions::Mode::FAIL, 0.02};
  behaviour.fail_status = static_cast<std::uint8_t>(nmr::ActionResultStatus::TF_UNAVAILABLE);
  Harness h(behaviour);
  ASSERT_TRUE(h.wait_ready()) << "mock server 没有上线";

  nmr::ActionBudget budget;
  budget.timeout_s = 3.0;
  budget.post_check_window_s = 0.5;

  auto node = std::make_unique<nmr::AsyncActionNode>(
    "align_tower", align_request(),
    [](const nmr::Blackboard &, double now_s) {
      // 后验会合格，但服务端已经说 TF 不可用 -> 不该走到后验。
      nmr::PostCheckResult result;
      result.truth = nmr::Truth::TRUE;
      result.evidence.observed_at_s = now_s;
      result.evidence.received_s = now_s;
      return result;
    },
    budget, h.transport);

  nmr::Blackboard bb;
  nmr::TickContext ctx{0.0, 0};
  ASSERT_EQ(node->tick(bb, ctx), nmr::TickStatus::RUNNING);

  const bool failed = spin_until(h.executor, kWait, [&] {
    ctx.now_s = h.wall_elapsed();
    ++ctx.tick_index;
    return node->tick(bb, ctx) == nmr::TickStatus::FAILURE;
  });
  ASSERT_TRUE(failed);
  // TF_UNAVAILABLE 单独成码，不是笼统的 FAILURE：
  // 它是"证据链断了"，重试大概率没用，应该先修 TF。
  EXPECT_EQ(node->failure(), nmr::ActionFailure::RESULT_TF_UNAVAILABLE);
}

TEST(RosTransportTest, AsyncNodeTimeoutCancelsRealGoal)
{
  // NO_RESPONSE：服务端永不回结果。任务层必须按自己的 timeout_s 收场并真的取消。
  Harness h({nmr::MockActions::Mode::NO_RESPONSE, 0.02});
  ASSERT_TRUE(h.wait_ready()) << "mock server 没有上线";

  nmr::ActionBudget budget;
  budget.timeout_s = 0.4;
  budget.post_check_window_s = 0.2;

  auto node = std::make_unique<nmr::AsyncActionNode>(
    "align_tower", align_request(),
    [](const nmr::Blackboard &, double now_s) {
      nmr::PostCheckResult result;
      result.truth = nmr::Truth::UNKNOWN;
      result.evidence.observed_at_s = now_s;
      result.evidence.received_s = now_s;
      return result;
    },
    budget, h.transport);

  nmr::Blackboard bb;
  nmr::TickContext ctx{0.0, 0};
  ASSERT_EQ(node->tick(bb, ctx), nmr::TickStatus::RUNNING);

  const bool failed = spin_until(h.executor, kWait, [&] {
    ctx.now_s = h.wall_elapsed();
    ++ctx.tick_index;
    return node->tick(bb, ctx) == nmr::TickStatus::FAILURE;
  });
  ASSERT_TRUE(failed);
  EXPECT_EQ(node->failure(), nmr::ActionFailure::RESULT_TIMEOUT);
  EXPECT_EQ(node->cancels_sent(), 1u);

  // 让取消请求真的送达服务端。
  const bool cancelled = spin_until(h.executor, std::chrono::milliseconds(800),
                                    [&] { return h.mock->cancels_requested() > 0; });
  EXPECT_TRUE(cancelled) << "超时后必须真的 cancel 掉 goal，否则车还在动";
}

TEST(CancelDisposition, EveryRaceWindowHasADefinedOutcome)
{
  using nvwa::mission::RosActionTransport;
  using Disposition = nvwa::mission::RosActionTransport::CancelDisposition;

  // 找不到 inflight 记录：没什么可取消的（可能是拼错的 token）。
  EXPECT_EQ(
    RosActionTransport::plan_cancel(/*found=*/false, /*terminal=*/false, /*has_handle=*/false),
    Disposition::NOTHING);
  EXPECT_EQ(
    RosActionTransport::plan_cancel(false, false, true), Disposition::NOTHING);

  // 已终态：结果已经处理过，再取消没有意义。
  EXPECT_EQ(
    RosActionTransport::plan_cancel(/*found=*/true, /*terminal=*/true, /*has_handle=*/false),
    Disposition::NOTHING);
  EXPECT_EQ(
    RosActionTransport::plan_cancel(true, true, true), Disposition::NOTHING);

  // 正常路径：handle 已在，立刻发取消。
  EXPECT_EQ(
    RosActionTransport::plan_cancel(/*found=*/true, /*terminal=*/false, /*has_handle=*/true),
    Disposition::SEND_NOW);

  // **关键窗口**：goal 响应还没到（没有 handle）。旧实现会在这里丢弃取消；
  // 现在必须记下意图并在响应回调里补发 —— 这是本用例存在的全部理由。
  EXPECT_EQ(
    RosActionTransport::plan_cancel(/*found=*/true, /*terminal=*/false, /*has_handle=*/false),
    Disposition::SEND_ON_ACCEPT);
}
