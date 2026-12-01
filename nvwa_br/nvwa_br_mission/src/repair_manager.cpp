#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_interfaces/msg/mission_ack.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <nvwa_interfaces/msg/controller_command.hpp>
#include <nvwa_interfaces/msg/controller_feedback.hpp>
#include <nvwa_common/repair_verification.hpp>
#ifdef NVWA_HAS_BTCPP
#include <behaviortree_cpp/bt_factory.h>
#endif
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
using Directive = nvwa_interfaces::msg::MissionDirective;
using Ack = nvwa_interfaces::msg::MissionAck;
using Tower = nvwa_interfaces::msg::TowerState;
using Command = nvwa_interfaces::msg::ControllerCommand;
using Feedback = nvwa_interfaces::msg::ControllerFeedback;
namespace
{
  double toSeconds(const builtin_interfaces::msg::Time &v)
  {
    return static_cast<double>(v.sec) + static_cast<double>(v.nanosec) * 1.e-9;
  }
  nvwa::RepairSnapshot snapshot(const Tower &t)
  {
    return {t.tower_id, t.layers_bottom_to_top, t.top_orientation, t.state_version,
            t.confidence, toSeconds(t.header.stamp),
            t.verified && t.header.frame_id == "map" && t.tower_id == t.site_id};
  }
}
class BRRepairManager final : public rclcpp::Node
{
public:
  BRRepairManager() : Node("br_repair_manager"),
                      verification_(static_cast<unsigned>(
                          declare_parameter<int>("required_visual_frames", 3)))
  {
    enabled_ = declare_parameter<bool>("enable_repair", false);
    controller_timeout_ = declare_parameter<double>("controller_timeout_s", 15.);
    visual_timeout_ = declare_parameter<double>("visual_timeout_s", 8.);
    if (controller_timeout_ <= 0 || visual_timeout_ <= 0)
      throw std::invalid_argument("repair timeouts must be positive");
    ack_pub_ = create_publisher<Ack>("/br/mission/ack", 10);
    command_pub_ = create_publisher<Command>("/br/controller/command", 10);
    directive_sub_ = create_subscription<Directive>("/br/mission/directives", 10,
                                                    [this](Directive::ConstSharedPtr m)
                                                    { directive(*m); });
    feedback_sub_ = create_subscription<Feedback>("/br/controller/feedback", 10,
                                                  [this](Feedback::ConstSharedPtr m)
                                                  { feedback(*m); });
    observed_sub_ = create_subscription<Tower>("/br/tower/observed", 10,
                                               [this](Tower::ConstSharedPtr m)
                                               { observed(*m); });
    reference_sub_ = create_subscription<Tower>("/br/tower/finished_reference", 10,
                                                [this](Tower::ConstSharedPtr m)
                                                { reference(*m); });
#ifdef NVWA_HAS_BTCPP
    // A real BehaviorTree.CPP subtree: the two asynchronous guards are
    // nonblocking and poll the independently verified controller/vision state.
    BT::BehaviorTreeFactory factory;
    factory.registerSimpleAction("AwaitControllerFeedback",
                                 [this](BT::TreeNode &)
                                 {
                                   const auto phase = verification_.phase();
                                   if (phase == nvwa::RepairPhase::FAILED)
                                     return BT::NodeStatus::FAILURE;
                                   if (phase == nvwa::RepairPhase::WAIT_CONTROLLER)
                                     return BT::NodeStatus::RUNNING;
                                   return BT::NodeStatus::SUCCESS;
                                 });
    factory.registerSimpleAction("VerifyRestoredTower",
                                 [this](BT::TreeNode &)
                                 {
                                   const auto phase = verification_.phase();
                                   if (phase == nvwa::RepairPhase::FAILED)
                                     return BT::NodeStatus::FAILURE;
                                   if (phase == nvwa::RepairPhase::COMPLETE)
                                     return BT::NodeStatus::SUCCESS;
                                   return BT::NodeStatus::RUNNING;
                                 });
    bt_ = std::make_unique<BT::Tree>(factory.createTreeFromText(
        "<root BTCPP_format=\"4\" main_tree_to_execute=\"Repair\">"
        "<BehaviorTree ID=\"Repair\"><Sequence>"
        "<AwaitControllerFeedback/><VerifyRestoredTower/>"
        "</Sequence></BehaviorTree></root>"));
#endif
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]
                               { checkTimeout(); });
    RCLCPP_WARN(get_logger(), "BR repair manager enabled=%s; no success without actual STM32 feedback and visual recheck",
                enabled_ ? "true" : "false");
  }

private:
  void publishAck(bool success, const std::string &reason, uint64_t version = 0)
  {
    if (!active_)
      return;
    Ack a;
    a.header.stamp = now();
    a.sequence = active_->sequence;
    a.operation = "REPAIR_TOWER";
    a.success = success;
    a.reason = reason;
    a.world_version = version;
    ack_pub_->publish(a);
    if (!success)
      RCLCPP_ERROR(get_logger(), "Repair refused: %s", reason.c_str());
    active_.reset();
  }
  void reference(const Tower &s)
  {
    const auto v = snapshot(s);
    if (!v.trusted || v.layers.empty() ||
        (v.top != "RED_UP" && v.top != "BLUE_UP") ||
        v.confidence < .8 || v.timestamp <= 0 || v.tower_id < 1 || v.tower_id > 8)
      return;
    auto it = baselines_.find(v.tower_id);
    if (it == baselines_.end() || v.world_version > it->second.world_version)
      baselines_[v.tower_id] = v;
  }
  void directive(const Directive &d)
  {
    if (d.operation != "REPAIR_TOWER")
      return;
    if (!enabled_)
    {
      Ack a;
      a.header.stamp = now();
      a.sequence = d.sequence;
      a.operation = d.operation;
      a.success = false;
      a.reason = "REPAIR_DISABLED";
      ack_pub_->publish(a);
      return;
    }
    if (active_)
    {
      Ack a;
      a.header.stamp = now();
      a.sequence = d.sequence;
      a.operation = d.operation;
      a.success = false;
      a.reason = "REPAIR_BUSY";
      ack_pub_->publish(a);
      return;
    }
    if (d.tower_id < 1 || d.tower_id > 8 || d.sequence == 0 || d.sequence > UINT32_MAX)
    {
      Ack a;
      a.header.stamp = now();
      a.sequence = d.sequence;
      a.operation = d.operation;
      a.success = false;
      a.reason = "INVALID_SEQUENCE_OR_TOWER";
      ack_pub_->publish(a);
      return;
    }
    const auto it = baselines_.find(d.tower_id);
    if (it == baselines_.end() || !verification_.begin(it->second,
                                                       static_cast<uint32_t>(d.sequence)))
    {
      Ack a;
      a.header.stamp = now();
      a.sequence = d.sequence;
      a.operation = d.operation;
      a.success = false;
      a.reason = "NO_VERIFIED_ORIGINAL_TOWER_REFERENCE";
      ack_pub_->publish(a);
      return;
    }
    const double age = now().seconds() - toSeconds(d.header.stamp);
    if (d.sequence <= last_sequence_ || d.source_event_id.empty() || age < 0 || age > .5)
    {
      verification_.fail("STALE_DIRECTIVE");
      return;
    }
    last_sequence_ = d.sequence;
    active_ = d;
    phase_start_ = std::chrono::steady_clock::now();
    Command cmd;
    cmd.header.stamp = now();
    cmd.sequence = d.sequence;
    cmd.operation = "REPAIR_TOWER";
    cmd.tower_id = d.tower_id;
    cmd.operation_id = d.source_event_id;
    command_stamp_ = toSeconds(cmd.header.stamp);
    command_pub_->publish(cmd);
  }
  void feedback(const Feedback &f)
  {
    if (!active_ || f.operation != "REPAIR_TOWER" ||
        f.sequence != active_->sequence || f.tower_id != active_->tower_id)
      return;
    const double age = now().seconds() - toSeconds(f.header.stamp);
    if (age < 0 || age > .5 || toSeconds(f.header.stamp) <= command_stamp_)
      return;
    if (!f.fault.empty() || !f.controller_healthy)
    {
      verification_.fail("LOWER_CONTROLLER_FAULT");
      publishAck(false, "LOWER_CONTROLLER_FAULT:" + f.fault);
      return;
    }
    if (verification_.phase() != nvwa::RepairPhase::WAIT_CONTROLLER)
      return;
    // Stamp receipt at the BR clock, not firmware clock; trustworthy only
    // after strict sequence match. Actual actuator confirmation comes from MCU.
    const double receipt = now().seconds();
    if (verification_.onFeedback(static_cast<uint32_t>(f.sequence),
                                 f.command_received, f.controller_healthy, f.operation_completed,
                                 f.physical_result_verified && f.actuator_stopped, receipt))
    {
      post_action_stamp_ = receipt;
      phase_start_ = std::chrono::steady_clock::now();
    }
  }
  void observed(const Tower &s)
  {
    if (!active_ || verification_.phase() != nvwa::RepairPhase::WAIT_VISUAL ||
        s.tower_id != active_->tower_id)
      return;
    const double ts = toSeconds(s.header.stamp), first = toSeconds(s.first_evidence_header.stamp), age = now().seconds() - ts;
    if (s.first_evidence_header.frame_id != "map" || first <= post_action_stamp_ || first > ts || age < 0 || age > .5 || !std::isfinite(s.confidence) || s.confidence > 1)
      return;
    const bool complete = verification_.observe(snapshot(s));
#ifndef NVWA_HAS_BTCPP
    // BehaviorTree.CPP not installed: independent fail-closed state machine.
    if (complete)
      publishAck(true,
                 "STM32_OPERATION_AND_THREE_FRESH_VERIFIED_VISUAL_FRAMES",
                 verification_.verifiedVersion());
#else
    (void)complete; // ACK emitted only after BT subtree returns SUCCESS
#endif
  }
  void checkTimeout()
  {
    if (!active_)
      return;
#ifdef NVWA_HAS_BTCPP
    if (bt_)
    {
      const auto result = bt_->tickOnce();
      if (result == BT::NodeStatus::SUCCESS)
      {
        publishAck(true, "BT_SUCCESS_CONTROLLER_AND_VISUAL_RECHECK",
                   verification_.verifiedVersion());
        return;
      }
      if (result == BT::NodeStatus::FAILURE)
      {
        publishAck(false, "BT_REPAIR_SUBTREE_FAILED");
        return;
      }
    }
#endif
    const double elapsed = std::chrono::duration<double>(
                               std::chrono::steady_clock::now() - phase_start_)
                               .count();
    if (verification_.phase() == nvwa::RepairPhase::WAIT_CONTROLLER &&
        elapsed > controller_timeout_)
    {
      verification_.fail("CONTROLLER_FEEDBACK_TIMEOUT");
      publishAck(false, "CONTROLLER_FEEDBACK_TIMEOUT");
    }
    else if (verification_.phase() == nvwa::RepairPhase::WAIT_VISUAL &&
             elapsed > visual_timeout_)
    {
      verification_.fail("VISUAL_RECHECK_TIMEOUT");
      publishAck(false, "VISUAL_RECHECK_TIMEOUT");
    }
  }
  uint64_t last_sequence_ = 0;
  double command_stamp_ = 0, post_action_stamp_ = 0;
  bool enabled_ = false;
  double controller_timeout_ = 15., visual_timeout_ = 8.;
  nvwa::RepairVerification verification_;
#ifdef NVWA_HAS_BTCPP
  std::unique_ptr<BT::Tree> bt_;
#endif
  std::map<int, nvwa::RepairSnapshot> baselines_;
  std::optional<Directive> active_;
  std::chrono::steady_clock::time_point phase_start_{};
  rclcpp::Publisher<Ack>::SharedPtr ack_pub_;
  rclcpp::Publisher<Command>::SharedPtr command_pub_;
  rclcpp::Subscription<Directive>::SharedPtr directive_sub_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_sub_;
  rclcpp::Subscription<Tower>::SharedPtr observed_sub_, reference_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<BRRepairManager>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("br_repair_manager"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
