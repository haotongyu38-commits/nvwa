#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nvwa_interfaces/msg/navigation_target.hpp>
#include <nvwa_interfaces/msg/navigation_outcome.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_interfaces/msg/mission_ack.hpp>
#include <nvwa_interfaces/msg/mission_checkpoint.hpp>
#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>

using Navigation = nav2_msgs::action::NavigateToPose;
using NavTarget = nvwa_interfaces::msg::NavigationTarget;
using Outcome = nvwa_interfaces::msg::NavigationOutcome;
using Directive = nvwa_interfaces::msg::MissionDirective;
using Ack = nvwa_interfaces::msg::MissionAck;
using Checkpoint = nvwa_interfaces::msg::MissionCheckpoint;
using GoalHandle = rclcpp_action::ClientGoalHandle<Navigation>;
using Key = std::pair<std::string, int32_t>;

class Nav2Owner final : public rclcpp::Node
{
public:
  Nav2Owner() : Node("br_nav2_owner")
  {
    enabled_ = declare_parameter<bool>("enable_navigation", false);
    action_name_ = declare_parameter<std::string>("nav2_action_name", "navigate_to_pose");
    timeout_s_ = declare_parameter<double>("cancel_timeout_s", 4.0);
    client_ = rclcpp_action::create_client<Navigation>(this, action_name_);
    checkpoint_pub_ = create_publisher<Checkpoint>("/br/mission/current_checkpoint", 10);
    ack_pub_ = create_publisher<Ack>("/br/mission/ack", 10);
    result_pub_ = create_publisher<Outcome>("/br/mission/navigation_outcome", 10);
    target_sub_ = create_subscription<NavTarget>("/br/mission/navigation_target", 10,
                                                 [this](NavTarget::ConstSharedPtr m)
                                                 { onTarget(*m); });
    directive_sub_ = create_subscription<Directive>("/br/mission/directives", 10,
                                                    [this](Directive::ConstSharedPtr m)
                                                    { onDirective(*m); });
    watchdog_ = create_wall_timer(std::chrono::milliseconds(200),
                                  [this]()
                                  { checkTimeout(); });
    RCLCPP_WARN(get_logger(), "Nav2 goal ownership adapter initialized (enable_navigation=%s)",
                enabled_ ? "true" : "false");
  }

private:
  void publishAck(uint64_t sequence, const std::string &operation, bool ok,
                  const std::string &reason, uint64_t version)
  {
    Ack out;
    out.header.stamp = now();
    out.sequence = sequence;
    out.operation = operation;
    out.success = ok;
    out.reason = reason;
    out.world_version = version;
    ack_pub_->publish(out);
  }
  void publishOutcome(const std::string &state, const std::string &reason)
  {
    if (!active_task_)
      return;
    Outcome out;
    out.header.stamp = now();
    out.task_name = active_task_->task_name;
    out.target_id = active_task_->target_id;
    out.world_version = active_task_->world_version;
    out.outcome = state;
    out.detail = reason;
    result_pub_->publish(out);
  }
  void onTarget(const NavTarget &target)
  {
    if (target.task_name.empty() || target.target_id < 0 ||
        target.target_pose.header.frame_id.empty() ||
        target.target_pose.header.stamp.sec < 0)
      return;
    if (hold_latched_)
      return;
    if (!enabled_)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                           "Navigation disabled by default: will not send Nav2 goals");
      return;
    }
    // The Nav2 adapter owns every goal it sends. It will not supersede active goals.
    if (active_handle_ || sending_ || pending_cancel_)
    {
      RCLCPP_WARN(get_logger(), "Reject competing Nav2 target while goal active");
      return;
    }
    const auto key = Key{target.task_name, target.target_id};
    catalog_[key] = target; // retain target geometry, not a stale path
    sendGoal(target, std::nullopt);
  }
  void onDirective(const Directive &d)
  {
    if (d.operation == "CANCEL_CURRENT_NAV")
    {
      // No V1 release confirmation exists. Block subsequent goals even if cancel fails.
      hold_latched_ = true;
      if (!enabled_)
      {
        publishAck(d.sequence, d.operation, false, "NAVIGATION_DISABLED", d.world_version);
        return;
      }
      if (pending_cancel_)
      {
        publishAck(d.sequence, d.operation, false, "CANCEL_ALREADY_PENDING", d.world_version);
        return;
      }
      if (sending_)
      {
        publishAck(d.sequence, d.operation, false, "GOAL_ACCEPTANCE_PENDING", d.world_version);
        return;
      }
      if (!active_handle_)
      {
        // Cannot certify another Nav2 client isn't driving the robot.
        publishAck(d.sequence, d.operation, false, "NO_OWNED_ACTIVE_GOAL", d.world_version);
        return;
      }
      pending_cancel_ = Cancel{d.sequence, d.operation, d.world_version, now()};
      client_->async_cancel_goal(active_handle_,
                                 [this](rclcpp_action::Client<Navigation>::CancelResponse::SharedPtr response)
                                 {
                                   if (!pending_cancel_)
                                     return;
                                   if (!response || response->goals_canceling.empty())
                                   {
                                     failCancel("NAV2_CANCEL_REJECTED");
                                   }
                                   // ACK only after wrapped Action result says CANCELED, NOT here.
                                 });
    }
    else if (d.operation == "RESUME_REPLAN")
    {
      publishAck(d.sequence, d.operation, false, "HOLD_RELEASE_NOT_CONFIRMED", d.world_version);
    }
    // CONFIRM_SAFE_HOLD belongs exclusively to the independent chassis safety owner.
    // REPAIR_TOWER belongs to an operation/behavior-tree owner.
  }
  void sendGoal(const NavTarget &target,
                std::optional<std::pair<uint64_t, std::string>> reply)
  {
    if (!client_->action_server_is_ready())
    {
      if (reply)
        publishAck(reply->first, reply->second, false, "NAV2_SERVER_UNAVAILABLE",
                   target.world_version);
      return;
    }
    sending_ = true;
    auto request = Navigation::Goal();
    request.pose = target.target_pose;
    // Always force the current ROS time; the target geometry and frame stay unchanged.
    request.pose.header.stamp = now();
    active_task_ = target;
    typename rclcpp_action::Client<Navigation>::SendGoalOptions opts;
    opts.goal_response_callback =
        [this, reply, version = target.world_version](
            GoalHandle::SharedPtr handle)
    {
      sending_ = false;
      if (!handle)
      {
        publishOutcome("REJECTED", "NAV2_REJECTED_GOAL");
        active_task_.reset();
        if (reply)
          publishAck(reply->first, reply->second, false,
                     "NAV2_REJECTED_GOAL", version);
        return;
      }
      active_handle_ = handle;
      if (active_task_)
      {
        Checkpoint cp;
        cp.header.stamp = now();
        cp.task_name = active_task_->task_name;
        cp.target_id = active_task_->target_id;
        cp.world_version = active_task_->world_version;
        checkpoint_pub_->publish(cp);
      }
      if (reply)
        publishAck(reply->first, reply->second, true,
                   "NAV2_GOAL_ACCEPTED_REPLANNING", version);
    };
    opts.result_callback = [this](const GoalHandle::WrappedResult &result)
    {
      if (pending_cancel_)
      {
        if (result.code == rclcpp_action::ResultCode::CANCELED)
        {
          auto cancel = *pending_cancel_;
          pending_cancel_.reset();
          publishAck(cancel.sequence, cancel.operation, true,
                     "NAV2_RESULT_CANCELED", cancel.world_version);
        }
        else
          failCancel("NAV2_RESULT_NOT_CANCELED");
      }
      const std::string state =
          result.code == rclcpp_action::ResultCode::SUCCEEDED ? "SUCCEEDED" : result.code == rclcpp_action::ResultCode::CANCELED ? "CANCELED"
                                                                                                                                 : "FAILED";
      publishOutcome(state, "Nav2 action result");
      active_handle_.reset();
      active_task_.reset();
    };
    client_->async_send_goal(request, opts);
  }
  void failCancel(const std::string &reason)
  {
    if (!pending_cancel_)
      return;
    auto pending = *pending_cancel_;
    pending_cancel_.reset();
    publishAck(pending.sequence, pending.operation, false, reason, pending.world_version);
  }
  void checkTimeout()
  {
    if (!pending_cancel_)
      return;
    if ((now() - pending_cancel_->started).seconds() > timeout_s_)
      failCancel("NAV2_CANCEL_TIMEOUT");
  }
  struct Cancel
  {
    uint64_t sequence;
    std::string operation;
    uint64_t world_version;
    rclcpp::Time started;
  };
  bool enabled_ = false, sending_ = false, hold_latched_ = false;
  double timeout_s_ = 4;
  std::string action_name_;
  std::optional<NavTarget> active_task_;
  std::optional<Cancel> pending_cancel_;
  std::map<Key, NavTarget> catalog_;
  GoalHandle::SharedPtr active_handle_;
  rclcpp_action::Client<Navigation>::SharedPtr client_;
  rclcpp::Publisher<Ack>::SharedPtr ack_pub_;
  rclcpp::Publisher<Checkpoint>::SharedPtr checkpoint_pub_;
  rclcpp::Publisher<Outcome>::SharedPtr result_pub_;
  rclcpp::Subscription<NavTarget>::SharedPtr target_sub_;
  rclcpp::Subscription<Directive>::SharedPtr directive_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Nav2Owner>());
  rclcpp::shutdown();
}
