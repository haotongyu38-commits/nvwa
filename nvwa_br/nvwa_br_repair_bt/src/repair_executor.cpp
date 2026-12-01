#include <behaviortree_cpp_v3/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_interfaces/msg/mission_ack.hpp>
#include <nvwa_interfaces/msg/controller_command.hpp>
#include <nvwa_interfaces/msg/controller_feedback.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <nvwa_interfaces/msg/eight_tower_world.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <nvwa_common/repair_event_gate.hpp>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <stdexcept>
#include <utility>
#include <optional>
#include <string>
using Directive = nvwa_interfaces::msg::MissionDirective;
using Ack = nvwa_interfaces::msg::MissionAck;
using Command = nvwa_interfaces::msg::ControllerCommand;
using Feedback = nvwa_interfaces::msg::ControllerFeedback;
using State = nvwa_interfaces::msg::TowerState;
using World = nvwa_interfaces::msg::EightTowerWorld;
using Health = nvwa_interfaces::msg::LocalizationHealth;

namespace
{
  using Clock = std::chrono::steady_clock;
  double stamp(const builtin_interfaces::msg::Time &t)
  {
    return double(t.sec) + double(t.nanosec) * 1e-9;
  }
  struct Shared
  {
    rclcpp::Node *node = nullptr;
    rclcpp::Publisher<Command>::SharedPtr cmd_pub;
    std::optional<Directive> active;
    std::map<int, State> baseline;
    std::optional<Feedback> feedback;
    std::optional<State> observation;
    std::optional<State> frozen_baseline;
    double command_stamp = 0;
    std::string failure;
    Clock::time_point started{}, visual_started{};
    double post_action_ros_stamp = 0;
    double last_visual_stamp = 0;
    int visual_hits = 0;
    double controller_timeout = 12., visual_timeout = 8.;
    int required_visual_frames = 3;
  };
  class CheckTrustedReference final : public BT::SyncActionNode
  {
  public:
    CheckTrustedReference(const std::string &n, const BT::NodeConfiguration &c,
                          std::shared_ptr<Shared> s) : BT::SyncActionNode(n, c), s_(std::move(s)) {}
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus tick() override
    {
      if (!s_->active)
      {
        s_->failure = "NO_ACTIVE_REPAIR";
        return BT::NodeStatus::FAILURE;
      }
      const auto tower = s_->active->tower_id;
      const auto it = s_->baseline.find(tower);
      if (tower < 1 || tower > 8 || it == s_->baseline.end() || !it->second.verified ||
          it->second.header.frame_id != "map" || (it->second.top_orientation != "RED_UP" && it->second.top_orientation != "BLUE_UP") ||
          it->second.layers_bottom_to_top.empty() || it->second.state_version != s_->active->reference_version)
      {
        s_->failure = "NO_TRUSTED_FINISHED_REFERENCE";
        return BT::NodeStatus::FAILURE;
      }
      s_->frozen_baseline = it->second;
      return BT::NodeStatus::SUCCESS;
    }

  private:
    std::shared_ptr<Shared> s_;
  };
  class RequestRepair final : public BT::StatefulActionNode
  {
  public:
    RequestRepair(const std::string &n, const BT::NodeConfiguration &c,
                  std::shared_ptr<Shared> s) : BT::StatefulActionNode(n, c), s_(std::move(s)) {}
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus onStart() override
    {
      if (!s_->active)
        return BT::NodeStatus::FAILURE;
      s_->feedback.reset();
      s_->started = Clock::now();
      Command c;
      c.header.stamp = s_->node->now();
      s_->command_stamp = stamp(c.header.stamp);
      c.sequence = s_->active->sequence;
      c.operation = "REPAIR_TOWER";
      c.tower_id = s_->active->tower_id;
      c.operation_id = s_->active->source_event_id;
      s_->cmd_pub->publish(c);
      return BT::NodeStatus::RUNNING;
    }
    BT::NodeStatus onRunning() override
    {
      if (Clock::now() - s_->started > std::chrono::duration<double>(s_->controller_timeout))
      {
        s_->failure = "CONTROLLER_OPERATION_TIMEOUT";
        return BT::NodeStatus::FAILURE;
      }
      if (!s_->feedback)
        return BT::NodeStatus::RUNNING;
      const auto &f = *s_->feedback;
      if (!s_->active || f.sequence != s_->active->sequence ||
          f.operation != "REPAIR_TOWER" || f.tower_id != s_->active->tower_id)
        return BT::NodeStatus::RUNNING;
      const double age = s_->node->now().seconds() - stamp(f.header.stamp);
      if (age < 0 || age > .5 || stamp(f.header.stamp) <= s_->command_stamp)
        return BT::NodeStatus::RUNNING;
      if (!f.fault.empty() || !f.controller_healthy)
      {
        s_->failure = "CONTROLLER_REPAIR_FAULT:" + f.fault;
        return BT::NodeStatus::FAILURE;
      }
      if (!f.command_received || !f.operation_completed || !f.physical_result_verified || !f.actuator_stopped)
        return BT::NodeStatus::RUNNING;
      s_->post_action_ros_stamp = s_->node->now().seconds();
      s_->feedback.reset();
      return BT::NodeStatus::SUCCESS;
    }
    void onHalted() override
    {
      // Cancelling this BT does NOT prove hardware motion stopped; external HOLD is required.
      s_->failure = "REPAIR_ACTION_INTERRUPTED_HARDWARE_STOP_UNCONFIRMED";
    }

  private:
    std::shared_ptr<Shared> s_;
  };
  class VerifyRecovery final : public BT::StatefulActionNode
  {
  public:
    VerifyRecovery(const std::string &n, const BT::NodeConfiguration &c,
                   std::shared_ptr<Shared> s) : BT::StatefulActionNode(n, c), s_(std::move(s)) {}
    static BT::PortsList providedPorts() { return {}; }
    BT::NodeStatus onStart() override
    {
      s_->visual_started = Clock::now();
      s_->visual_hits = 0;
      s_->last_visual_stamp = s_->post_action_ros_stamp;
      return BT::NodeStatus::RUNNING;
    }
    BT::NodeStatus onRunning() override
    {
      if (Clock::now() - s_->visual_started > std::chrono::duration<double>(s_->visual_timeout))
      {
        s_->failure = "POST_REPAIR_VISION_TIMEOUT";
        return BT::NodeStatus::FAILURE;
      }
      if (!s_->active || !s_->observation)
        return BT::NodeStatus::RUNNING;
      const auto &obs = *s_->observation;
      if (obs.tower_id != s_->active->tower_id || !obs.verified ||
          obs.header.frame_id != "map" || stamp(obs.header.stamp) <= s_->last_visual_stamp)
        return BT::NodeStatus::RUNNING;
      const auto it = s_->baseline.find(obs.tower_id);
      if (!s_->frozen_baseline || it == s_->baseline.end() || it->second.state_version != s_->frozen_baseline->state_version)
      {
        s_->failure = "REFERENCE_CHANGED";
        return BT::NodeStatus::FAILURE;
      }
      const auto &base = *s_->frozen_baseline;
      const double ts = stamp(obs.header.stamp), age = s_->node->now().seconds() - ts;
      const double first = stamp(obs.first_evidence_header.stamp);
      if (obs.site_id != obs.tower_id || obs.first_evidence_header.frame_id != "map" || first <= s_->post_action_ros_stamp || first > ts || age < 0 || age > .5)
        return BT::NodeStatus::RUNNING;
      if (ts - s_->last_visual_stamp > .5)
        s_->visual_hits = 0;
      const bool matched = (obs.layers_bottom_to_top == base.layers_bottom_to_top &&
                            obs.top_orientation == base.top_orientation &&
                            obs.top_orientation != "UNKNOWN" && std::isfinite(obs.confidence) && obs.confidence >= .8f && obs.confidence <= 1.f);
      s_->last_visual_stamp = stamp(obs.header.stamp);
      if (!matched)
      {
        s_->visual_hits = 0;
        return BT::NodeStatus::RUNNING;
      }
      if (++s_->visual_hits >= s_->required_visual_frames)
        return BT::NodeStatus::SUCCESS;
      return BT::NodeStatus::RUNNING;
    }
    void onHalted() override { s_->failure = "VISION_VERIFICATION_INTERRUPTED"; }

  private:
    std::shared_ptr<Shared> s_;
  };
} // namespace

class RepairExecutor final : public rclcpp::Node
{
public:
  RepairExecutor() : Node("br_repair_bt")
  {
    enabled_ = declare_parameter<bool>("enable_repair_execution", false);
    shared_ = std::make_shared<Shared>();
    shared_->node = this;
    shared_->controller_timeout = declare_parameter<double>("controller_timeout_s", 12.0);
    shared_->visual_timeout = declare_parameter<double>("vision_timeout_s", 8.0);
    shared_->required_visual_frames = declare_parameter<int>("required_visual_frames", 3);
    if (shared_->controller_timeout <= 0 || shared_->visual_timeout <= 0 ||
        shared_->required_visual_frames < 2)
      throw std::invalid_argument("invalid repair timing");
    shared_->cmd_pub = create_publisher<Command>("/br/controller/command", 10);
    ack_pub_ = create_publisher<Ack>("/br/mission/ack", 10);
    refs_ = create_subscription<State>("/br/tower/finished_reference", 10,
                                       [this](State::ConstSharedPtr m)
                                       {
                                         if (!m->verified || m->tower_id < 1 || m->tower_id > 8 ||
                                             m->site_id != m->tower_id || m->state_version == 0 ||
                                             m->confidence < .8f || m->header.stamp.sec <= 0 ||
                                             m->header.frame_id != "map" ||
                                             (m->top_orientation != "RED_UP" && m->top_orientation != "BLUE_UP"))
                                           return;
                                         auto it = shared_->baseline.find(m->tower_id);
                                         if (it != shared_->baseline.end() && m->state_version <= it->second.state_version)
                                           return;
                                         shared_->baseline[m->tower_id] = *m;
                                       });
    observed_ = create_subscription<State>("/br/tower/observed", 10,
                                           [this](State::ConstSharedPtr m)
                                           {
                                             if (m->verified)
                                               shared_->observation = *m;
                                           });
    feedback_ = create_subscription<Feedback>("/br/controller/feedback", 10,
                                              [this](Feedback::ConstSharedPtr m)
                                              {
                                                if (shared_->active && m->sequence == shared_->active->sequence &&
                                                    m->operation == "REPAIR_TOWER" &&
                                                    m->tower_id == shared_->active->tower_id)
                                                  shared_->feedback = *m;
                                              });
    world_sub_ = create_subscription<World>("/br/world/eight_towers", 10, [this](World::ConstSharedPtr m)
                                            {
      if(m->header.frame_id=="map"&&fresh(m->header,.5)&&(!world_||m->world_revision>=world_->world_revision))world_=m; });
    health_sub_ = create_subscription<Health>("/br/localization/health", 10, [this](Health::ConstSharedPtr m)
                                              {
      if(m->header.frame_id=="map"&&fresh(m->header,.5))health_=m; });
    directives_ = create_subscription<Directive>("/br/mission/directives", 10,
                                                 [this](Directive::ConstSharedPtr m)
                                                 { onDirective(*m); });
    factory_.registerBuilder<CheckTrustedReference>("CheckTrustedReference",
                                                    [s = shared_](const auto &n, const auto &c)
                                                    { return std::make_unique<CheckTrustedReference>(n, c, s); });
    factory_.registerBuilder<RequestRepair>("RequestRepairAndWaitForHardware",
                                            [s = shared_](const auto &n, const auto &c)
                                            { return std::make_unique<RequestRepair>(n, c, s); });
    factory_.registerBuilder<VerifyRecovery>("VerifyVisualRecovery",
                                             [s = shared_](const auto &n, const auto &c)
                                             { return std::make_unique<VerifyRecovery>(n, c, s); });
    const auto file = ament_index_cpp::get_package_share_directory("nvwa_br_repair_bt") +
                      "/trees/repair.xml";
    tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromFile(file));
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]
                               { tick(); });
    RCLCPP_WARN(get_logger(), "BR repair BT enabled=%s (requires actual ReceiveData feedback)",
                enabled_ ? "true" : "false");
  }

private:
  bool fresh(const std_msgs::msg::Header &h, double ttl)
  {
    const double t = stamp(h.stamp), n = now().seconds();
    return h.stamp.sec >= 0 && h.stamp.nanosec < 1000000000u && t > 0 && t <= n && n - t <= ttl;
  }
  bool healthy() { return health_ && fresh(health_->header, .5) && health_->odom_valid && health_->global_pose_valid; }
  static nvwa::TowerFact fact(const State &t)
  {
    return {t.tower_id, t.site_id, t.state_version, stamp(t.header.stamp), t.confidence, t.top_orientation, t.layers_bottom_to_top, t.verified};
  }
  bool currentEvent(const Directive &d)
  {
    nvwa::RepairEventIdentity e{d.tower_id, d.reference_version, d.change_event_version, d.source_event_id};
    if (!nvwa::validRepairEvent(e) || !world_ || !fresh(world_->header, .5) || !healthy() ||
        !d.world_version || world_->world_revision < d.world_version)
      return false;
    const size_t i = e.tower - 1;
    const auto &a = world_->finished_reference[i];
    const auto &b = world_->observed[i];
    return world_->reference_exists[i] && world_->observed_fresh[i] && a.header.frame_id == "map" && b.header.frame_id == "map" &&
           nvwa::currentRepairEvent(e, fact(a), fact(b), world_->change_event_version[i], world_->unresolved_change[i], now().seconds());
  }
  void sendAck(const Directive &d, bool success, const std::string &reason)
  {
    Ack msg;
    msg.header.stamp = now();
    msg.operation = d.operation;
    msg.sequence = d.sequence;
    msg.success = success;
    msg.reason = reason;
    msg.world_version = d.world_version;
    if (success && shared_->observation)
      msg.world_version = std::max(msg.world_version, shared_->observation->state_version);
    ack_pub_->publish(msg);
  }
  void onDirective(const Directive &d)
  {
    if (d.operation != "REPAIR_TOWER")
      return;
    if (!enabled_)
    {
      sendAck(d, false, "REPAIR_EXECUTOR_DISABLED");
      return;
    }
    if (shared_->active)
    {
      sendAck(d, false, "REPAIR_ALREADY_ACTIVE");
      return;
    }
    const double age = now().seconds() - stamp(d.header.stamp);
    if (d.tower_id < 1 || d.tower_id > 8 || d.sequence <= last_sequence_ || d.sequence > UINT32_MAX || d.header.frame_id != "map" || !fresh(d.header, .5) || !currentEvent(d) || age < 0 || age > .5)
    {
      sendAck(d, false, "INVALID_TOWER_OR_SEQUENCE");
      return;
    }
    last_sequence_ = d.sequence;
    shared_->frozen_baseline.reset();
    shared_->active = d;
    shared_->failure.clear();
    shared_->observation.reset();
    shared_->feedback.reset();
  }
  void tick()
  {
    if (!shared_->active)
      return;
    try
    {
      if (!healthy())
        throw std::runtime_error("LOCALIZATION_LOST_STOP_UNCONFIRMED");
      if (!shared_->frozen_baseline && !currentEvent(*shared_->active))
        throw std::runtime_error("REPAIR_EVENT_CHANGED_BEFORE_COMMAND");
      if (shared_->frozen_baseline)
      {
        auto ref = shared_->baseline.find(shared_->active->tower_id);
        if (ref == shared_->baseline.end() || ref->second.state_version != shared_->frozen_baseline->state_version)
          throw std::runtime_error("REFERENCE_CHANGED_STOP_UNCONFIRMED");
      }
      const auto result = tree_->tickRoot();
      if (result == BT::NodeStatus::RUNNING)
        return;
      const auto d = *shared_->active;
      const bool success = result == BT::NodeStatus::SUCCESS;
      sendAck(d, success, success ? "HARDWARE_AND_FRESH_VISION_VERIFIED" : shared_->failure);
      tree_->haltTree();
      shared_->active.reset();
      shared_->feedback.reset();
    }
    catch (const std::exception &e)
    {
      const auto d = *shared_->active;
      sendAck(d, false, std::string("BT_EXCEPTION:") + e.what());
      tree_->haltTree();
      shared_->active.reset();
    }
  }
  World::ConstSharedPtr world_;
  Health::ConstSharedPtr health_;
  rclcpp::Subscription<World>::SharedPtr world_sub_;
  rclcpp::Subscription<Health>::SharedPtr health_sub_;
  uint64_t last_sequence_ = 0;
  bool enabled_ = false;
  std::shared_ptr<Shared> shared_;
  BT::BehaviorTreeFactory factory_;
  std::unique_ptr<BT::Tree> tree_;
  rclcpp::Publisher<Ack>::SharedPtr ack_pub_;
  rclcpp::Subscription<Directive>::SharedPtr directives_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_;
  rclcpp::Subscription<State>::SharedPtr refs_, observed_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<RepairExecutor>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("repair_bt"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
