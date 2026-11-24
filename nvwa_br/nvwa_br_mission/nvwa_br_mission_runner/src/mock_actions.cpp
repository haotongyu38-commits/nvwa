#include "nvwa_br_mission_runner/mock_actions.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <utility>

namespace nvwa::mission
{
namespace
{
template <typename ActionT>
typename rclcpp_action::Server<ActionT>::SharedPtr make_server(
  rclcpp::Node * node, const std::string & name,
  std::function<typename MockActions::Behaviour()> get_behaviour,
  MockActions::Counters & counters, std::mutex & mutex,
  std::vector<rclcpp::TimerBase::SharedPtr> & timers, std::vector<std::shared_ptr<void>> & parked,
  std::function<typename ActionT::Result::SharedPtr(const std::uint8_t &, const std::string &)>
    make_result)
{
  using GoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;

  auto handle_goal = [node, get_behaviour, &counters, &mutex](
                       const rclcpp_action::GoalUUID &,
                       std::shared_ptr<const typename ActionT::Goal>) {
    const auto behaviour = get_behaviour();
    {
      std::lock_guard<std::mutex> lock(mutex);
      ++counters.goals_seen;
    }
    if (behaviour.mode == MockActions::Mode::REJECT) {
      std::lock_guard<std::mutex> lock(mutex);
      ++counters.goals_rejected;
      RCLCPP_INFO(node->get_logger(), "mock[%s] 拒绝 goal（mode=REJECT）", node->get_name());
      return rclcpp_action::GoalResponse::REJECT;
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      ++counters.goals_accepted;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  };

  auto handle_cancel = [node, get_behaviour, &counters, &mutex, &timers, make_result](
                         const std::shared_ptr<GoalHandle> goal_handle) {
    const auto behaviour = get_behaviour();
    {
      std::lock_guard<std::mutex> lock(mutex);
      ++counters.cancels_requested;
    }
    if (!behaviour.honor_cancel) {
      // 故意不接受 cancel：用来验证"取消不生效"时任务层不会误判为成功。
      RCLCPP_INFO(node->get_logger(), "mock[%s] 拒绝 cancel（honor_cancel=false）",
                  node->get_name());
      return rclcpp_action::CancelResponse::REJECT;
    }

    // 接受取消之后必须**真的回一个结果**。
    //
    // 很多 server 实现以为"接受了取消就够了"—— 不够：客户端还在等 Result，
    // 没有结果它就一直挂着，任务层只能靠自己的 timeout 收场。
    // 这里用定时器而不是在本回调里直接 `canceled()`：rclcpp_action 在调用
    // `handle_cancel` 时持有 goal handle 的锁，重入有风险。
    auto timer = node->create_wall_timer(std::chrono::milliseconds(1), [goal_handle, make_result]() {
      if (!goal_handle->is_active()) {
        return;   // 已经被别的路径收场了
      }
      goal_handle->canceled(
        make_result(static_cast<std::uint8_t>(ActionResultStatus::PREEMPTED),
                    "cancelled by client"));
    });
    {
      std::lock_guard<std::mutex> lock(mutex);
      timers.push_back(timer);
    }
    RCLCPP_INFO(node->get_logger(), "mock[%s] 接受 cancel", node->get_name());
    return rclcpp_action::CancelResponse::ACCEPT;
  };

  auto handle_accepted = [node, get_behaviour, &counters, &mutex, &timers, &parked, make_result](
                           const std::shared_ptr<GoalHandle> goal_handle) {
    const auto behaviour = get_behaviour();

    if (behaviour.mode == MockActions::Mode::NO_RESPONSE) {
      // 永不响应。goal 会一直挂着，由任务层自己的 timeout_s 与 cancel 收场。
      //
      // 用一个长定时器**保住 goal handle**：不留任何引用的话，
      // 在本进程内观察到的行为是"取消请求到了，但 is_canceling() 很晚才为真"。
      auto keepalive = node->create_wall_timer(std::chrono::seconds(600), []() {});
      {
        std::lock_guard<std::mutex> lock(mutex);
        timers.push_back(keepalive);
        parked.push_back(goal_handle);
      }
      RCLCPP_INFO(node->get_logger(), "mock[%s] 接受 goal 但永不响应（mode=NO_RESPONSE）",
                  node->get_name());
      return;
    }

    // 延迟回结果的定时器必须被持有，否则在被触发前就析构了。
    auto timer = node->create_wall_timer(
      std::chrono::duration<double>(std::max(0.0, behaviour.delay_s)),
      [node, get_behaviour, &counters, &mutex, goal_handle, make_result]() {
        const auto current = get_behaviour();

        // 已经被别的路径收场（取消/中止）—— 再调 `succeed()` 会抛
        // "invalid transition from state CANCELED with event SUCCEED"。
        // 真实 server 也必须做这个检查，否则一次取消就能让 server 崩掉。
        if (!goal_handle->is_active()) {
          return;
        }

        // 已取消：按 PREEMPTED 正常结束（不是 abort）。
        // 真实 server 也大多这么做 —— 取消是一个**正常**结局，不是异常。
        if (goal_handle->is_canceling()) {
          const auto result =
            make_result(static_cast<std::uint8_t>(ActionResultStatus::PREEMPTED),
                        "cancelled by client");
          goal_handle->canceled(result);
          std::lock_guard<std::mutex> lock(mutex);
          ++counters.results_sent;
          RCLCPP_INFO(node->get_logger(), "mock[%s] 回 PREEMPTED", node->get_name());
          return;
        }

        if (current.mode == MockActions::Mode::ABORT) {
          const auto result =
            make_result(static_cast<std::uint8_t>(ActionResultStatus::ABORTED), "aborted by mock");
          goal_handle->abort(result);
          std::lock_guard<std::mutex> lock(mutex);
          ++counters.results_sent;
          RCLCPP_INFO(node->get_logger(), "mock[%s] abort", node->get_name());
          return;
        }

        if (current.mode == MockActions::Mode::FAIL) {
          // ResultCode 仍是 SUCCEEDED，只是业务 status 非 0。
          // 这正是真实系统里最常见的失败形态，任务层必须按 status 判。
          const auto result = make_result(current.fail_status, "mock business failure");
          goal_handle->succeed(result);
          std::lock_guard<std::mutex> lock(mutex);
          ++counters.results_sent;
          RCLCPP_INFO(node->get_logger(), "mock[%s] 回业务失败 status=%u", node->get_name(),
                      static_cast<unsigned>(current.fail_status));
          return;
        }

        const auto result =
          make_result(static_cast<std::uint8_t>(ActionResultStatus::SUCCESS), "mock success");
        goal_handle->succeed(result);
        std::lock_guard<std::mutex> lock(mutex);
        ++counters.results_sent;
        RCLCPP_INFO(node->get_logger(), "mock[%s] 回 SUCCESS", node->get_name());
      });

    {
      std::lock_guard<std::mutex> lock(mutex);
      timers.push_back(timer);
    }
  };

  return rclcpp_action::create_server<ActionT>(node, name, handle_goal, handle_cancel,
                                              handle_accepted);
}
}  // namespace

// ---------------------------------------------------------------------------
// MockActions
// ---------------------------------------------------------------------------
MockActions::MockActions(const Behaviour & behaviour, std::string node_name,
                         std::string align_action, std::string place_action,
                         const rclcpp::NodeOptions & options)
: rclcpp::Node(std::move(node_name), options), behaviour_(behaviour)
{
  auto get_behaviour = [this]() {
    std::lock_guard<std::mutex> lock(mutex_);
    return behaviour_;
  };

  align_server_ = make_server<AlignAction>(
    this, align_action, get_behaviour, *counters_, mutex_, timers_, parked_goals_,
    [node = this](const std::uint8_t & status, const std::string & message) {
      (void)node;
      auto result = std::make_shared<AlignAction::Result>();
      result->status = status;
      result->message = message;
      return result;
    });

  place_server_ = make_server<PlaceAction>(
    this, place_action, get_behaviour, *counters_, mutex_, timers_, parked_goals_,
    [node = this](const std::uint8_t & status, const std::string & message) {
      (void)node;
      auto result = std::make_shared<PlaceAction::Result>();
      result->status = status;
      result->message = message;
      return result;
    });

  RCLCPP_INFO(get_logger(), "mock action servers 已启动：%s, %s", align_action.c_str(),
              place_action.c_str());
}

void MockActions::set_behaviour(const Behaviour & behaviour)
{
  std::lock_guard<std::mutex> lock(mutex_);
  behaviour_ = behaviour;
}

MockActions::Behaviour MockActions::behaviour() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return behaviour_;
}

std::uint64_t MockActions::goals_seen() const
{
  return counters_ ? counters_->goals_seen : 0;
}

std::uint64_t MockActions::goals_accepted() const
{
  return counters_ ? counters_->goals_accepted : 0;
}

std::uint64_t MockActions::goals_rejected() const
{
  return counters_ ? counters_->goals_rejected : 0;
}

std::uint64_t MockActions::cancels_requested() const
{
  return counters_ ? counters_->cancels_requested : 0;
}

std::uint64_t MockActions::results_sent() const
{
  return counters_ ? counters_->results_sent : 0;
}
}  // namespace nvwa::mission
