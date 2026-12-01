#include <rclcpp/rclcpp.hpp>
#include <nvwa_common/mustika_sequence.hpp>
#include <nvwa_common/material_recipe.hpp>
#include <nvwa_interfaces/msg/mustika_task.hpp>
#include <nvwa_interfaces/msg/mustika_stage_feedback.hpp>
#include <nvwa_interfaces/msg/mustika_placement_evidence.hpp>
#include <nvwa_interfaces/msg/mustika_stage_status.hpp>
#include <nvwa_interfaces/msg/main_task_status.hpp>
#include <nvwa_interfaces/msg/main_task_feedback.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <optional>
#include <stdexcept>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <memory>
using Task = nvwa_interfaces::msg::MustikaTask;
using Feedback = nvwa_interfaces::msg::MustikaStageFeedback;
using Evidence = nvwa_interfaces::msg::MustikaPlacementEvidence;
using Status = nvwa_interfaces::msg::MustikaStageStatus;
using Selection = nvwa_interfaces::msg::MainTaskStatus;
using Terminal = nvwa_interfaces::msg::MainTaskFeedback;
using Health = nvwa_interfaces::msg::LocalizationHealth;
class MustikaShadow final : public rclcpp::Node
{
public:
  MustikaShadow() : Node("br_mustika_shadow")
  {
    enabled_ = declare_parameter<bool>("enable_shadow", false);
    bind_main_ = declare_parameter<bool>("bind_main_task", false);
    auto_plan_ = declare_parameter<bool>("automatic_material_plan", false);
    if (auto_plan_ && !bind_main_)
      throw std::invalid_argument("automatic plan requires bind_main_task");
    stage_timeout_ = declare_parameter<double>("stage_timeout_s", 5.);
    overall_timeout_ = declare_parameter<double>("overall_timeout_s", 45.);
    if (!std::isfinite(stage_timeout_) || stage_timeout_ <= 0 || !std::isfinite(overall_timeout_) ||
        overall_timeout_ < stage_timeout_)
      throw std::invalid_argument("Invalid timeouts");
    status_ = create_publisher<Status>("/br/diagnostics/mustika_stage", 10);
    terminal_ = create_publisher<Terminal>("/br/diagnostics/main_task_feedback", 10);
    health_ = create_subscription<Health>("/br/localization/health", 10, [this](Health::ConstSharedPtr m)
                                          { health_snapshot_ = m; });
    selected_ = create_subscription<Selection>("/br/diagnostics/main_task_status", 10, [this](Selection::ConstSharedPtr m)
                                               {
      if(!enabled_||!bind_main_||fault_latched_||m->header.frame_id!="map"||!fresh(m->header)||!m->diagnostic_only||m->execution_authorized)return;
      if(m->phase=="INTERRUPTED"||m->phase=="INTERRUPTED_STOP_UNCONFIRMED"||m->phase=="FAULT_OR_INTERRUPTED"){stop();return;}
      if(m->phase=="SELECTED"&&m->task=="COLLECT_MUSTIKA"&&!sequence_.active()&&m->sequence&&m->world_revision&&!m->identity.empty()){
        if(auto_plan_){
          nvwa::MaterialRecipe r{m->task,m->identity,m->goal_id,m->rule_id,m->target_up_color,m->target_id,m->objects,m->source_item_ids,
            m->destination_id,{m->destination_min.x,m->destination_min.y,m->destination_min.z},
            {m->destination_max.x,m->destination_max.y,m->destination_max.z},m->radius_m,m->measured_destination};
          if(!m->automatic_plan||!healthy()||!nvwa::validMaterialRecipe(r))return;
          nvwa::MustikaTask t{m->sequence,m->identity,r.destination,r.min,r.max,r.radius};
          if(sequence_.start(t,now().seconds(),steady(),stage_timeout_,overall_timeout_)){
            selection_=*m;source_id_=r.source_ids.front();publish();
          }
        }else if(!m->automatic_plan)selection_=*m;
      } });
    task_ = create_subscription<Task>("/br/diagnostics/mustika_task", 10, [this](Task::ConstSharedPtr m)
                                      {
      if(auto_plan_||!enabled_||fault_latched_||m->header.frame_id!="map"||!fresh(m->header)||!m->measured_destination)return;
      if(bind_main_&&(!selection_||!healthy()||m->mission_sequence!=selection_->sequence||
         m->world_revision!=selection_->world_revision||m->target_id!=selection_->target_id||
         m->operation_id!=selection_->identity||stamp(m->header)<stamp(selection_->header)))return;
      nvwa::MustikaTask t{m->mission_sequence,m->operation_id,m->destination_id,
        {m->destination_min.x,m->destination_min.y,m->destination_min.z},
        {m->destination_max.x,m->destination_max.y,m->destination_max.z},m->radius_m};
      if(sequence_.start(t,now().seconds(),steady(),stage_timeout_,overall_timeout_))publish(); });
    feedback_ = create_subscription<Feedback>("/br/diagnostics/mustika_stage_feedback", 10, [this](Feedback::ConstSharedPtr m)
                                              {
      if(!enabled_||fault_latched_||!fresh(m->header)||(bind_main_&&!healthy()))return;
      if(auto_plan_&&(source_id_.empty()||m->source_item_id!=source_id_))return;
      const auto phase=sequence_.phase();
      sequence_.feedback({m->mission_sequence,m->operation_id,m->stage_sequence,m->stage,stamp(m->header),
        m->healthy,m->completed,m->confirmed,m->actuator_stopped,m->possession_known,m->holding},
        now().seconds(),steady());
      if(phase!=sequence_.phase())publish(); });
    evidence_ = create_subscription<Evidence>("/br/diagnostics/mustika_placement_evidence", 10, [this](Evidence::ConstSharedPtr m)
                                              {
      if(!enabled_||fault_latched_||(bind_main_&&!healthy())||!fresh(m->header)||m->header.frame_id!="map"||m->first_evidence_header.frame_id!="map")return;
      if(auto_plan_&&(source_id_.empty()||m->source_item_id!=source_id_))return;
      const auto phase=sequence_.phase();
      sequence_.observe({m->mission_sequence,m->operation_id,m->destination_id,stamp(m->header),
        stamp(m->first_evidence_header),m->confidence,m->radius_m,{m->center_map.x,m->center_map.y,m->center_map.z},m->independently_verified},
        now().seconds(),steady());
      if(phase!=sequence_.phase())publish(); });
    fault_ = create_subscription<std_msgs::msg::String>("/br/mission/fault", 10, [this](std_msgs::msg::String::ConstSharedPtr)
                                                        { stop(); });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]
                               {
      if(bind_main_&&sequence_.active()&&!healthy()){stop();return;}
      auto old=sequence_.phase();sequence_.tick(now().seconds(),steady());
      if(old!=sequence_.phase())publish(); });
  }

private:
  static double steady() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
  static double stamp(const std_msgs::msg::Header &h) { return double(h.stamp.sec) + h.stamp.nanosec * 1e-9; }
  bool fresh(const std_msgs::msg::Header &h)
  {
    const double age = now().seconds() - stamp(h);
    return h.stamp.sec >= 0 && h.stamp.nanosec < 1000000000u && stamp(h) > 0 && age >= 0 && age <= .5;
  }
  bool healthy() { return health_snapshot_ && fresh(health_snapshot_->header) && health_snapshot_->odom_valid && health_snapshot_->global_pose_valid; }
  void stop()
  {
    if (fault_latched_)
      return;
    fault_latched_ = true;
    if (sequence_.active())
    {
      sequence_.cancel();
      publish();
    }
    selection_.reset();
  }
  void terminal(bool ok)
  {
    if (!bind_main_ || !selection_ || selection_->sequence != sequence_.task().sequence)
      return;
    Terminal m;
    m.header.stamp = now();
    m.header.frame_id = "map";
    m.first_evidence_header.frame_id = "map";
    m.action_completion_header.frame_id = "map";
    if (ok)
    {
      m.first_evidence_header.stamp = rclcpp::Time(int64_t(std::llround(sequence_.firstEvidence() * 1e9)), get_clock()->get_clock_type());
      m.action_completion_header.stamp = rclcpp::Time(int64_t(std::llround(sequence_.releaseStamp() * 1e9)), get_clock()->get_clock_type());
    }
    m.sequence = selection_->sequence;
    m.world_revision = selection_->world_revision;
    m.identity = selection_->identity;
    m.task = selection_->task;
    m.target_id = selection_->target_id;
    m.healthy = ok;
    m.completed = ok;
    m.hardware_confirmed = ok;
    m.vision_confirmed = ok;
    m.actuator_stopped = ok;
    m.empty_tool_confirmed = ok && sequence_.possessionKnown() && !sequence_.holding();
    terminal_->publish(m);
    selection_.reset();
  }
  void publish()
  {
    Status m;
    m.header.stamp = now();
    m.header.frame_id = "map";
    m.mission_sequence = sequence_.task().sequence;
    m.operation_id = sequence_.task().operation_id;
    m.destination_id = sequence_.task().destination_id;
    m.source_item_id = source_id_;
    m.stage_sequence = sequence_.stageSequence();
    m.stage = nvwa::mustikaStageName(sequence_.phase());
    m.diagnostic_only = true;
    m.execution_authorized = false;
    m.possession_known = sequence_.possessionKnown();
    m.holding = sequence_.holding();
    m.reason = sequence_.reason();
    status_->publish(m);
    if (sequence_.phase() == nvwa::MustikaStage::Done)
    {
      terminal(true);
      sequence_.consume();
    }
    else if (sequence_.phase() == nvwa::MustikaStage::Fault)
    {
      fault_latched_ = true;
      terminal(false);
    }
  }
  bool auto_plan_ = false;
  std::string source_id_;
  bool enabled_ = false, fault_latched_ = false, bind_main_ = false;
  double stage_timeout_, overall_timeout_;
  nvwa::MustikaSequence sequence_;
  std::optional<Selection> selection_;
  Health::ConstSharedPtr health_snapshot_;
  rclcpp::Publisher<Terminal>::SharedPtr terminal_;
  rclcpp::Subscription<Selection>::SharedPtr selected_;
  rclcpp::Subscription<Health>::SharedPtr health_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::Subscription<Task>::SharedPtr task_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_;
  rclcpp::Subscription<Evidence>::SharedPtr evidence_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fault_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MustikaShadow>());
  rclcpp::shutdown();
}
