#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/tower_event.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_interfaces/msg/mission_ack.hpp>
#include <nvwa_interfaces/msg/mission_checkpoint.hpp>
#include <nvwa_common/interrupt.hpp>
#include <nvwa_common/repair_event_gate.hpp>
#include <nvwa_interfaces/msg/eight_tower_world.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <map>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <memory>
#include <string>
using TowerEvent = nvwa_interfaces::msg::TowerEvent;
using Directive = nvwa_interfaces::msg::MissionDirective;
using Ack = nvwa_interfaces::msg::MissionAck;
using Checkpoint = nvwa_interfaces::msg::MissionCheckpoint;
using World = nvwa_interfaces::msg::EightTowerWorld;
using Health = nvwa_interfaces::msg::LocalizationHealth;
class EventDispatcher final : public rclcpp::Node
{
public:
  EventDispatcher() : Node("br_event_dispatcher")
  {
    directive_pub_ = create_publisher<Directive>("/br/mission/directives", 10);
    fault_pub_ = create_publisher<std_msgs::msg::String>("/br/mission/fault", 10);
    ack_timeout_s_ = declare_parameter<double>("ack_timeout_s", 10.0);
    repair_ack_timeout_s_ = declare_parameter<double>("repair_ack_timeout_s", 30.0);
    if (!std::isfinite(ack_timeout_s_) || ack_timeout_s_ <= 0 || !std::isfinite(repair_ack_timeout_s_) || repair_ack_timeout_s_ <= 0)
      throw std::invalid_argument("Invalid ACK timeout");
    watchdog_ = create_wall_timer(std::chrono::milliseconds(250), [this]()
                                  { checkAckTimeout(); });
    event_sub_ = create_subscription<TowerEvent>("/br/tower/events", 10,
                                                 [this](TowerEvent::ConstSharedPtr m)
                                                 { onEvent(*m); });
    ack_sub_ = create_subscription<Ack>("/br/mission/ack", 10,
                                        [this](Ack::ConstSharedPtr m)
                                        { onAck(*m); });
    checkpoint_sub_ = create_subscription<Checkpoint>("/br/mission/current_checkpoint", 10,
                                                      [this](Checkpoint::ConstSharedPtr m)
                                                      { onCheckpoint(*m); });
    world_sub_ = create_subscription<World>("/br/world/eight_towers", 10, [this](World::ConstSharedPtr m)
                                            {
      if(m->header.frame_id=="map"&&fresh(m->header,.5)&&(!world_||m->world_revision>=world_->world_revision))world_=m; });
    health_sub_ = create_subscription<Health>("/br/localization/health", 10, [this](Health::ConstSharedPtr m)
                                              {
      if(m->header.frame_id=="map"&&fresh(m->header,.5))health_=m; });
    RCLCPP_INFO(get_logger(), "BR mission dispatcher: no motor or Nav2 direct commands");
  }

private:
  static double stamp(const std_msgs::msg::Header &h)
  {
    if (h.stamp.sec < 0 || h.stamp.nanosec >= 1000000000u)
      return -1;
    return double(h.stamp.sec) + h.stamp.nanosec * 1e-9;
  }
  bool fresh(const std_msgs::msg::Header &h, double ttl)
  {
    const double t = stamp(h), n = now().seconds();
    return t > 0 && t <= n && n - t <= ttl;
  }
  static nvwa::TowerFact fact(const nvwa_interfaces::msg::TowerState &t)
  {
    return {t.tower_id, t.site_id, t.state_version, stamp(t.header), t.confidence, t.top_orientation, t.layers_bottom_to_top, t.verified};
  }
  bool currentEvent(const nvwa::RepairEventIdentity &e)
  {
    if (!nvwa::validRepairEvent(e) || !world_ || !fresh(world_->header, .5) || !world_->world_revision ||
        !health_ || !fresh(health_->header, .5) || !health_->odom_valid || !health_->global_pose_valid)
      return false;
    const size_t i = e.tower - 1;
    return world_->reference_exists[i] && world_->observed_fresh[i] &&
           world_->finished_reference[i].header.frame_id == "map" && world_->observed[i].header.frame_id == "map" &&
           nvwa::currentRepairEvent(e, fact(world_->finished_reference[i]), fact(world_->observed[i]),
                                    world_->change_event_version[i], world_->unresolved_change[i], now().seconds());
  }
  void send(const std::string &operation, int tower_id, const std::string &task,
            uint64_t version)
  {
    Directive d;
    d.header.stamp = now();
    d.header.frame_id = "map";
    d.sequence = ++sequence_;
    d.operation = operation;
    d.source_event_id = active_event_id_;
    d.tower_id = tower_id;
    d.task_name = task;
    d.world_version = version;
    auto it = events_.find(active_event_id_);
    if (it != events_.end())
    {
      d.reference_version = it->second.reference;
      d.change_event_version = it->second.event;
    }
    if (operation == "REPAIR_TOWER")
    {
      if (it == events_.end() || it->second.tower != tower_id || !currentEvent(it->second))
      {
        fault("REPAIR_EVENT_STALE_OR_UNVERIFIED");
        return;
      }
      d.world_version = world_->world_revision;
    }
    waiting_ = operation;
    sent_at_ = now();
    sent_steady_ = std::chrono::steady_clock::now();
    directive_pub_->publish(d);
  }
  void fault(const std::string &reason)
  {
    if (fault_latched_)
      return;
    fault_latched_ = true;
    std_msgs::msg::String msg;
    msg.data = reason;
    fault_pub_->publish(msg);
    RCLCPP_ERROR(get_logger(), "Mission halted: %s", reason.c_str());
  }
  void checkAckTimeout()
  {
    if (!fault_latched_ && !waiting_.empty() &&
        (now() < sent_at_ || std::chrono::duration<double>(std::chrono::steady_clock::now() - sent_steady_).count() >= (waiting_ == "REPAIR_TOWER" ? repair_ack_timeout_s_ : ack_timeout_s_)))
      fault("ACK_TIMEOUT:" + waiting_);
  }
  void onCheckpoint(const Checkpoint &m)
  {
    if (fault_latched_)
      return;
    if (mission_.phase() != nvwa::MissionPhase::IDLE)
    {
      RCLCPP_WARN(get_logger(), "Refusing checkpoint overwrite while task/repair active");
      return;
    }
    if (m.task_name.empty() || m.target_id < 0)
      return;
    mission_.start({m.task_name, m.target_id, m.world_version});
  }
  void onEvent(const TowerEvent &m)
  {
    if (fault_latched_)
      return;
    nvwa::RepairEventIdentity e{m.tower_id, m.reference_version, m.current_version, m.event_id};
    if (m.event_type != "TOP_FLIPPED" || !nvwa::validRepairEvent(e) || events_.size() >= 4096)
      return;
    const double age = (now() - rclcpp::Time(m.header.stamp, get_clock()->get_clock_type())).seconds();
    if (m.header.frame_id != "map" || age < 0 || age > .5 || !std::isfinite(m.confidence) || m.confidence < .8 || m.confidence > 1)
      return;
    if (!mission_.pushEvent({m.event_id, m.tower_id}))
      return;
    events_.emplace(m.event_id, e);
    if (mission_.phase() == nvwa::MissionPhase::CANCEL_PENDING &&
        waiting_.empty())
    {
      active_event_id_ = m.event_id;
      active_repair_tower_ = m.tower_id;
      // An external Nav2/BT owner must cancel current goal and send sequenced ACK.
      send("CANCEL_CURRENT_NAV", m.tower_id, "", m.current_version);
    }
  }
  void onAck(const Ack &m)
  {
    if (fault_latched_)
      return;
    // Ignore a stale or spoofed-by-bug ACK from a prior directive.
    if (waiting_.empty() || m.sequence != sequence_ || m.operation != waiting_ || m.header.stamp.sec < 0 || m.header.stamp.nanosec >= 1000000000u)
      return;
    const auto ts = rclcpp::Time(m.header.stamp, get_clock()->get_clock_type());
    const double age = (now() - ts).seconds();
    if (ts <= sent_at_ || age < 0 || age > .5)
      return;
    if (!m.success)
    {
      RCLCPP_ERROR(get_logger(), "Mission adapter rejected %s: %s",
                   m.operation.c_str(), m.reason.c_str());
      fault("DIRECTIVE_NACK:" + m.operation + ":" + m.reason);
      waiting_.clear();
      return; // fail closed: never start repair or release hold
    }
    if (waiting_ == "CANCEL_CURRENT_NAV")
    {
      waiting_.clear();
      send("CONFIRM_SAFE_HOLD", active_repair_tower_, "", 0);
    }
    else if (waiting_ == "CONFIRM_SAFE_HOLD")
    {
      waiting_.clear();
      // Both Nav2 cancellation AND chassis hold separately acknowledged.
      mission_.cancellationAndStopAcknowledged();
      active_event_id_ = mission_.activeEvent()->id;
      active_repair_tower_ = mission_.activeEvent()->tower_id;
      send("REPAIR_TOWER", mission_.active()->target_id, "repair_tower", 0);
    }
    else if (waiting_ == "REPAIR_TOWER")
    {
      waiting_.clear();
      // V1 has no actual hold-release ACK. Do not chain a new repair or
      // resume navigation. A fresh plan and confirmed release are required.
      mission_.repairVerified(m.world_version);
      fault("REPAIR_VERIFIED_HOLD_RELEASE_NOT_IMPLEMENTED");
    }
    else if (waiting_ == "RESUME_REPLAN")
    {
      waiting_.clear();
      // An opponent may change another tower while the old goal is being re-planned.
      if (mission_.phase() == nvwa::MissionPhase::CANCEL_PENDING)
        send("CANCEL_CURRENT_NAV", -1, "", 0);
    }
  }
  std::map<std::string, nvwa::RepairEventIdentity> events_;
  World::ConstSharedPtr world_;
  Health::ConstSharedPtr health_;
  rclcpp::Subscription<World>::SharedPtr world_sub_;
  rclcpp::Subscription<Health>::SharedPtr health_sub_;
  nvwa::InterruptManager mission_;
  uint64_t sequence_ = 0;
  int active_repair_tower_ = -1;
  bool fault_latched_ = false;
  double ack_timeout_s_ = 10.0, repair_ack_timeout_s_ = 30.0;
  rclcpp::Time sent_at_{0, 0, RCL_ROS_TIME};
  std::chrono::steady_clock::time_point sent_steady_{};
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fault_pub_;
  std::string waiting_, active_event_id_;
  rclcpp::Publisher<Directive>::SharedPtr directive_pub_;
  rclcpp::Subscription<TowerEvent>::SharedPtr event_sub_;
  rclcpp::Subscription<Ack>::SharedPtr ack_sub_;
  rclcpp::Subscription<Checkpoint>::SharedPtr checkpoint_sub_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EventDispatcher>());
  rclcpp::shutdown();
}
