#include "nvwa_br_mission_runner/ros_transport.hpp"

#include <functional>
#include <utility>

namespace nvwa::mission
{
namespace
{
template <typename WrappedResult>
ActionOutcome make_outcome(const GoalToken & token, const WrappedResult & wrapped, double now_s)
{
  ActionOutcome outcome;
  outcome.token = token;
  outcome.received_at_s = now_s;

  switch (wrapped.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      if (wrapped.result != nullptr) {
        outcome.status = static_cast<ActionResultStatus>(wrapped.result->status);
        outcome.message = wrapped.result->message;
      } else {
        // SUCCEEDED 却没有 result —— 传输层内部异常。不能当成成功。
        outcome.status = ActionResultStatus::ABORTED;
        outcome.message = "ResultCode=SUCCEEDED 但 result 为空";
      }
      break;
    case rclcpp_action::ResultCode::CANCELED:
      // 被取消**不是**成功。协议里有 PREEMPTED 正好对应。
      outcome.status = ActionResultStatus::PREEMPTED;
      outcome.message = "goal 已被取消";
      break;
    case rclcpp_action::ResultCode::ABORTED:
      outcome.status = ActionResultStatus::ABORTED;
      outcome.message = "服务端主动中止了 goal";
      break;
    case rclcpp_action::ResultCode::UNKNOWN:
    default:
      outcome.status = ActionResultStatus::ABORTED;
      outcome.message = "结果码未知";
      break;
  }
  return outcome;
}
}  // namespace

// ---------------------------------------------------------------------------
// 构造
// ---------------------------------------------------------------------------
RosActionTransport::RosActionTransport(rclcpp::Node & node, std::string align_action,
                                       std::string place_action)
: node_(node)
{
  align_client_ = rclcpp_action::create_client<AlignAction>(&node_, std::move(align_action));
  place_client_ = rclcpp_action::create_client<PlaceAction>(&node_, std::move(place_action));
}

// ---------------------------------------------------------------------------
// 队列
// ---------------------------------------------------------------------------
void RosActionTransport::push(ActionOutcome outcome)
{
  std::lock_guard<std::mutex> lock(mutex_);
  results_.push_back(std::move(outcome));
}

std::optional<ActionOutcome> RosActionTransport::poll()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (results_.empty()) {
    return std::nullopt;
  }
  ActionOutcome outcome = results_.front();
  results_.pop_front();
  return outcome;
}

void RosActionTransport::forget(const GoalToken & token)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto it = inflight_.begin(); it != inflight_.end(); ++it) {
    if (it->token == token) {
      inflight_.erase(it);
      return;
    }
  }
}

bool RosActionTransport::has(const GoalToken & token) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto & entry : inflight_) {
    if (entry.token == token) {
      return true;
    }
  }
  return false;
}

std::size_t RosActionTransport::in_flight() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return inflight_.size();
}

std::size_t RosActionTransport::handles_ready() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::size_t count = 0;
  for (const auto & entry : inflight_) {
    if (entry.align || entry.place) {
      ++count;
    }
  }
  return count;
}

std::uint64_t RosActionTransport::rejected_goals() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return rejected_goals_;
}

// ---------------------------------------------------------------------------
// 提交
// ---------------------------------------------------------------------------
namespace
{
template <typename ActionT>
bool submit_generic(
  rclcpp::Node & node, typename rclcpp_action::Client<ActionT>::SharedPtr client,
  typename ActionT::Goal goal, const GoalToken & token,
  std::function<void(const typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr &)>
    store_handle,
  std::function<void(const GoalToken &)> forget,
  std::function<void(ActionOutcome)> push)
{
  if (!client) {
    return false;
  }
  // `action_server_is_ready()` 是**非阻塞**的即时判断。
  // 不用 `wait_for_action_server()`：它会在 tick 里阻塞，而 tick 必须有界。
  if (!client->action_server_is_ready()) {
    return false;
  }

  auto options = typename rclcpp_action::Client<ActionT>::SendGoalOptions();

  // goal 响应：拿 handle（供 cancel 用），或者报"被拒绝"。
  options.goal_response_callback =
    [store_handle, forget, push, node_ptr = &node, token](
      const typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr & handle) {
      if (!handle) {
        ActionOutcome outcome;
        outcome.token = token;
        outcome.status = ActionResultStatus::GOAL_REJECTED;
        outcome.message = "goal 被服务端拒绝";
        outcome.received_at_s = node_ptr->get_clock()->now().seconds();
        push(outcome);
        forget(token);
        return;
      }
      store_handle(handle);
    };

  options.result_callback =
    [forget, push, node_ptr = &node, token](
      const typename rclcpp_action::ClientGoalHandle<ActionT>::WrappedResult & wrapped) {
      push(make_outcome(token, wrapped, node_ptr->get_clock()->now().seconds()));
      forget(token);
    };

  client->async_send_goal(goal, options);
  return true;
}
}  // namespace

bool RosActionTransport::submit(const ActionRequest & request, const GoalToken & token)
{
  if (!token.valid()) {
    return false;
  }

  // P0-7：发送前校验（不动消息定义的版本）。goal 里没有 header/观测时刻/TTL，
  // 服务端无从判断目标有多旧，所以危险的 goal 只能在这里挡住。
  const std::string invalid_reason = validate_action_request(request);

  // P0-6：kind 必须显式穷举。旧实现把"不认识的 kind"当默认对位动作，
  // 一个拼写错误就是一次真实底盘运动 —— 拼写错误不是"想对位"。
  const ActionRoute route = route_for_kind(request.kind);
  if (!invalid_reason.empty() || route == ActionRoute::UNSUPPORTED) {
    // 拒绝路径：**不构造 goal、不注册 inflight、不调用 async_send_goal**。
    // 结论仍要回传给消费者（不只是打日志），否则"我发了但没反应"会变成黑洞。
    ActionOutcome rejected;
    rejected.token = token;
    rejected.status = ActionResultStatus::GOAL_REJECTED;
    rejected.message = invalid_reason.empty()
      ? ("UNSUPPORTED_ACTION_KIND: " + request.kind)
      : invalid_reason;
    rejected.received_at_s = node_.get_clock()->now().seconds();
    push(std::move(rejected));
    return false;
  }
  const bool is_place = route == ActionRoute::PLACE;

  {
    std::lock_guard<std::mutex> lock(mutex_);
    inflight_.push_back(InflightEntry{token, nullptr, nullptr});
  }

  auto forget_fn = [this](const GoalToken & t) { forget(t); };
  auto push_fn = [this](ActionOutcome outcome) { push(std::move(outcome)); };

  bool ok = false;
  if (is_place) {
    PlaceAction::Goal goal;
    goal.tower_slot = request.target_id;
    goal.layer = static_cast<std::uint8_t>(request.layer);
    goal.target_pose.x = request.target_pose[0];
    goal.target_pose.y = request.target_pose[1];
    goal.target_pose.theta = request.target_pose[2];
    goal.tolerances = {request.tolerances[0], request.tolerances[1], request.tolerances[2]};
    goal.timeout_s = request.goal_timeout_s;

    ok = submit_generic<PlaceAction>(
      node_, place_client_, goal, token,
      [this, token](const rclcpp_action::ClientGoalHandle<PlaceAction>::SharedPtr & handle) {
        bool cancel_pending = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          for (auto & entry : inflight_) {
            if (entry.token == token) {
              entry.place = handle;
              cancel_pending = entry.cancel_requested;
              break;
            }
          }
        }
        // cancel-before-accept：取消可能早于 goal 响应到达。补发必须在锁外，
        // 因为外部 Action API 可能同步回调进来（持锁调用会自锁）。
        if (cancel_pending && handle) {
          place_client_->async_cancel_goal(handle);
        }
      },
      forget_fn, push_fn);
  } else {
    AlignAction::Goal goal;
    goal.target_id = request.target_id;
    goal.target_pose.x = request.target_pose[0];
    goal.target_pose.y = request.target_pose[1];
    goal.target_pose.theta = request.target_pose[2];
    goal.tolerances = {request.tolerances[0], request.tolerances[1], request.tolerances[2]};
    goal.timeout_s = request.goal_timeout_s;

    ok = submit_generic<AlignAction>(
      node_, align_client_, goal, token,
      [this, token](const rclcpp_action::ClientGoalHandle<AlignAction>::SharedPtr & handle) {
        bool cancel_pending = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          for (auto & entry : inflight_) {
            if (entry.token == token) {
              entry.align = handle;
              cancel_pending = entry.cancel_requested;
              break;
            }
          }
        }
        // cancel-before-accept：取消可能早于 goal 响应到达。补发必须在锁外，
        // 因为外部 Action API 可能同步回调进来（持锁调用会自锁）。
        if (cancel_pending && handle) {
          align_client_->async_cancel_goal(handle);
        }
      },
      forget_fn, push_fn);
  }

  if (!ok) {
    // 没发出去：把刚登记的 entry 撤掉，否则 `in_flight()` 会永远显示有一条在途。
    forget(token);
    std::lock_guard<std::mutex> lock(mutex_);
    ++rejected_goals_;
  }
  return ok;
}

// ---------------------------------------------------------------------------
// 取消
// ---------------------------------------------------------------------------
RosActionTransport::CancelDisposition RosActionTransport::plan_cancel(
  bool found, bool terminal, bool has_handle)
{
  // 没记录 / 已终态：goal 已经结束或被忘掉，没有可取消的东西。
  if (!found || terminal) {
    return CancelDisposition::NOTHING;
  }
  // handle 已就绪：立刻取消。
  if (has_handle) {
    return CancelDisposition::SEND_NOW;
  }
  // handle 未到达：**不能丢**，记下意图，等 goal 响应回调补发。
  return CancelDisposition::SEND_ON_ACCEPT;
}

void RosActionTransport::cancel(const GoalToken & token)
{
  rclcpp_action::ClientGoalHandle<AlignAction>::SharedPtr align;
  rclcpp_action::ClientGoalHandle<PlaceAction>::SharedPtr place;
  CancelDisposition disposition = CancelDisposition::NOTHING;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto & entry : inflight_) {
      if (entry.token == token) {
        const bool has_handle = static_cast<bool>(entry.align) || static_cast<bool>(entry.place);
        disposition = plan_cancel(/*found=*/true, /*terminal=*/false, has_handle);
        // 先记意图再发送：即使 handle 为空的窗口里，这个标志也会让
        // goal 响应回调补发取消。
        entry.cancel_requested = true;
        align = entry.align;
        place = entry.place;
        break;
      }
    }
  }

  // 非阻塞：tick 里不允许等待。
  if (disposition == CancelDisposition::SEND_ON_ACCEPT) {
    // handle 未到：取消意图已记在 inflight_ 上，由 goal 响应回调补发。
    // 任务层仍须以 ActionBudget::timeout_s 兜底 —— 控制通路不依赖这一条。
    return;
  }
  if (align) {
    align_client_->async_cancel_goal(align);
    return;
  }
  if (place) {
    place_client_->async_cancel_goal(place);
    return;
  }

  // 走到这里说明既没有 handle 也不在 SEND_ON_ACCEPT 分支之外的可能只剩两种：
  //   1) goal 响应还没回来 —— 意图已记在 inflight_，由响应回调补发（不再丢失）；
  //   2) goal 已完成 —— no-op 是对的。
  //
  // 情况 1 是真问题：急停时恰好在这一小段窗口里，goal 就停不下来了。
  // 任务层的兜底是 `ActionBudget::timeout_s`：即使 cancel 丢了，goal 自己的
  // 超时也会让它停下；而且任务层不会因为"取消了但没确认"就继续下一个动作。
  // 这里不引入阻塞式等待，也不假装取消成功 —— 缺失被如实记录在文档里。
}

// ---------------------------------------------------------------------------
// server 状态
// ---------------------------------------------------------------------------
bool RosActionTransport::servers_ready() const
{
  return align_client_ && align_client_->action_server_is_ready() && place_client_ &&
         place_client_->action_server_is_ready();
}

bool RosActionTransport::wait_for_servers(std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  if (align_client_) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    if (!align_client_->wait_for_action_server(left > std::chrono::milliseconds::zero()
                                                 ? left
                                                 : std::chrono::milliseconds::zero())) {
      return false;
    }
  }
  if (place_client_) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    if (!place_client_->wait_for_action_server(left > std::chrono::milliseconds::zero()
                                                 ? left
                                                 : std::chrono::milliseconds::zero())) {
      return false;
    }
  }
  return true;
}
}  // namespace nvwa::mission
