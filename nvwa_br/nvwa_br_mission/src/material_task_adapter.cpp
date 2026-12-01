#include <rclcpp/rclcpp.hpp>
#include <nvwa_common/material_sequence.hpp>
#include <nvwa_common/material_recipe.hpp>
#include <nvwa_common/material_checkpoint.hpp>
#include <nvwa_interfaces/msg/main_task_status.hpp>
#include <nvwa_interfaces/msg/main_task_feedback.hpp>
#include <nvwa_interfaces/msg/material_plan.hpp>
#include <nvwa_interfaces/msg/material_stage_feedback.hpp>
#include <nvwa_interfaces/msg/material_target_alignment.hpp>
#include <nvwa_interfaces/msg/material_placement_evidence.hpp>
#include <nvwa_interfaces/msg/material_stage_status.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <memory>
#include <optional>
using Selection = nvwa_interfaces::msg::MainTaskStatus;
using Plan = nvwa_interfaces::msg::MaterialPlan;
using Feedback = nvwa_interfaces::msg::MaterialStageFeedback;
using Evidence = nvwa_interfaces::msg::MaterialPlacementEvidence;
using Status = nvwa_interfaces::msg::MaterialStageStatus;
using Terminal = nvwa_interfaces::msg::MainTaskFeedback;
using Tower = nvwa_interfaces::msg::TowerState;
using Health = nvwa_interfaces::msg::LocalizationHealth;
class MaterialAdapter final : public rclcpp::Node
{
public:
  MaterialAdapter() : Node("br_material_task_adapter")
  {
    enabled_ = declare_parameter<bool>("enable_shadow", false);
    require_binding_ = declare_parameter<bool>("require_target_binding", false);
    auto_plan_ = declare_parameter<bool>("automatic_material_plan", false);
    const auto directory = declare_parameter<std::string>("checkpoint_session_directory", "");
    if (!directory.empty())
      journal_ = std::make_unique<nvwa::MaterialCheckpointJournal>(directory);
    checkpoint_pub_ = create_publisher<std_msgs::msg::String>("/br/diagnostics/material_checkpoint", 10);
    binding_ = create_subscription<nvwa_interfaces::msg::MaterialTargetAlignment>("/br/diagnostics/material_target_alignment", 10, [this](nvwa_interfaces::msg::MaterialTargetAlignment::ConstSharedPtr m)
                                                                                  { binding_value_ = m; });
    timeout_ = declare_parameter<double>("stage_timeout_s", 8.);
    total_ = declare_parameter<double>("task_timeout_s", 120.);
    if (!std::isfinite(timeout_) || timeout_ <= 0 || !std::isfinite(total_) || total_ < timeout_)
      throw std::invalid_argument("Invalid material timeout");
    status_ = create_publisher<Status>("/br/diagnostics/material_stage", 10);
    terminal_ = create_publisher<Terminal>("/br/diagnostics/main_task_feedback", 10);
    selected_ = create_subscription<Selection>("/br/diagnostics/main_task_status", 10, [this](Selection::ConstSharedPtr m)
                                               {
      if(!enabled_||latched_||m->header.frame_id!="map"||!fresh(m->header)||!m->diagnostic_only||m->execution_authorized)return;
      if(m->phase=="INTERRUPTED_STOP_UNCONFIRMED"||m->phase=="FAULT_OR_INTERRUPTED"||m->phase=="INTERRUPTED"){stop();return;}
      if(m->phase=="SELECTED"&&m->sequence&&m->world_revision&&!m->identity.empty()&&(m->task=="BUILD_TOWER"||m->task=="TRANSFER")&&!sequence_.active()&&!waiting_ref_){
        if(auto_plan_){
          nvwa::MaterialRecipe r{m->task,m->identity,m->goal_id,m->rule_id,m->target_up_color,m->target_id,m->objects,m->source_item_ids};
          if(!m->automatic_plan||!healthy()||!nvwa::validMaterialRecipe(r))return;
          if(sequence_.start({m->sequence,m->world_revision,m->identity,m->task,m->identity,m->rule_id,
            m->target_up_color,m->target_id,m->objects},now().seconds(),steady(),timeout_,total_)){
            source_ids_=m->source_item_ids;selection_.reset();publish();
          }
        }else if(!m->automatic_plan)selection_=*m;
      } });
    health_ = create_subscription<Health>("/br/localization/health", 10, [this](Health::ConstSharedPtr m)
                                          { health_snapshot_ = m; });
    plans_ = create_subscription<Plan>("/br/diagnostics/material_plan", 10, [this](Plan::ConstSharedPtr m)
                                       {
      if(auto_plan_||!enabled_||latched_||!selection_||!healthy()||!fresh(m->header)||m->header.frame_id!="map"||
         !m->approved_plan||m->mission_sequence!=selection_->sequence||m->world_revision!=selection_->world_revision||
         m->identity!=selection_->identity||m->task!=selection_->task||m->target_id!=selection_->target_id||
         m->operation_id!=m->identity||stamp(m->header)<stamp(selection_->header))return;
      if(sequence_.start({m->mission_sequence,m->world_revision,m->identity,m->task,m->operation_id,m->rule_id,
        m->target_up_color,m->target_id,m->objects},now().seconds(),steady(),timeout_,total_)){source_ids_.clear();selection_.reset();publish();} });
    feedback_ = create_subscription<Feedback>("/br/diagnostics/material_stage_feedback", 10, [this](Feedback::ConstSharedPtr m)
                                              {
      if(!enabled_||latched_||!healthy()||!fresh(m->header))return;
      if(auto_plan_&&!sourceMatches(m->source_item_id))return;
      auto old=sequence_.phase();
      bool bound=m->target_bound;
      if(require_binding_&&(old==nvwa::MaterialStage::Acquire||old==nvwa::MaterialStage::Align)){
        const auto& b=binding_value_;
        bound=bound&&b&&b->valid&&b->diagnostic_only&&!b->execution_authorized&&fresh(b->header)&&
          b->header.frame_id==m->evidence_header.frame_id&&b->header.stamp==m->evidence_header.stamp&&
          b->mission_sequence==m->mission_sequence&&b->operation_id==m->operation_id&&b->object==m->object&&
          b->stage_sequence==m->stage_sequence&&b->target_id==sequence_.plan().target_id&&
          (!auto_plan_||sourceMatches(b->source_item_id));
      }
      sequence_.feedback({m->mission_sequence,m->operation_id,m->stage,m->object,m->stage_sequence,stamp(m->header),
        stamp(m->evidence_header),m->healthy,m->completed,m->confirmed,m->actuator_stopped,m->possession_known,m->holding,bound},
        now().seconds(),steady());
      if(old!=sequence_.phase())changed(); });
    evidence_ = create_subscription<Evidence>("/br/diagnostics/material_placement_evidence", 10, [this](Evidence::ConstSharedPtr m)
                                              {
      if(!enabled_||latched_||!healthy()||!fresh(m->header)||m->header.frame_id!="map"||m->first_evidence_header.frame_id!="map")return;
      if(auto_plan_&&!sourceMatches(m->source_item_id))return;
      if(sequence_.observe({m->mission_sequence,m->operation_id,m->object,m->stage_sequence,m->target_id,
        stamp(m->header),stamp(m->first_evidence_header),m->independently_verified,m->destination_verified},now().seconds(),steady()))changed(); });
    refs_ = create_subscription<Tower>("/br/tower/finished_reference", 10, [this](Tower::ConstSharedPtr m)
                                       {
      if(!waiting_ref_||latched_||!healthy()||!fresh(m->header)||m->header.frame_id!="map"||
         m->first_evidence_header.frame_id!="map"||!m->verified||!m->state_version||
         !std::isfinite(m->confidence)||m->confidence<.8||m->confidence>1)return;
      const auto& p=sequence_.plan();
      if(m->tower_id!=p.target_id||m->site_id!=p.target_id||m->build_mission_sequence!=p.sequence||
         m->build_operation_id!=p.operation_id||m->layers_bottom_to_top!=p.objects||m->top_orientation!=p.top||
         stamp(m->first_evidence_header)<=sequence_.releaseStamp()||stamp(m->first_evidence_header)>stamp(m->header))return;
      finish(true,m->first_evidence_header); });
    faults_ = create_subscription<std_msgs::msg::String>("/br/mission/fault", 10, [this](std_msgs::msg::String::ConstSharedPtr)
                                                         { stop(); });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]
                               {
      if(latched_||(!sequence_.active()&&!waiting_ref_))return;
      if(!healthy()||(waiting_ref_&&steady()>=ref_deadline_)){stop();return;}
      auto old=sequence_.phase();sequence_.tick(now().seconds(),steady());if(old!=sequence_.phase())changed(); });
  }

private:
  bool sourceMatches(const std::string &id) const
  {
    return !id.empty() && sequence_.index() < source_ids_.size() && id == source_ids_[sequence_.index()];
  }
  static double steady() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
  static double stamp(const std_msgs::msg::Header &h)
  {
    if (h.stamp.sec < 0 || h.stamp.nanosec >= 1000000000u)
      return -1;
    return double(h.stamp.sec) + h.stamp.nanosec * 1e-9;
  }
  bool fresh(const std_msgs::msg::Header &h)
  {
    const double t = stamp(h), n = now().seconds();
    return t > 0 && t <= n && n - t <= .5;
  }
  bool healthy() { return health_snapshot_ && fresh(health_snapshot_->header) && health_snapshot_->odom_valid && health_snapshot_->global_pose_valid; }
  bool checkpoint(const std::string &phase)
  {
    if (!sequence_.plan().sequence)
      return true;
    try
    {
      auto c = nvwa::captureMaterialCheckpoint(sequence_, source_ids_, phase, now().seconds());
      std_msgs::msg::String msg;
      msg.data = nvwa::encodeMaterialCheckpoint(c);
      if (journal_)
        journal_->save(c);
      checkpoint_pub_->publish(msg);
      return true;
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(get_logger(), "Material checkpoint failed: %s", e.what());
      latched_ = true;
      sequence_.cancel();
      waiting_ref_ = false;
      return false;
    }
  }
  void publish(const std::string &override_stage = "", bool record = true)
  {
    Status m;
    m.header.stamp = now();
    m.header.frame_id = "map";
    const auto &p = sequence_.plan();
    m.mission_sequence = p.sequence;
    m.operation_id = p.operation_id;
    m.target_id = p.target_id;
    m.stage_sequence = sequence_.stageSequence();
    m.object_index = sequence_.index();
    if (p.sequence)
    {
      m.object = sequence_.object();
      m.task = p.task;
      if (sequence_.index() < source_ids_.size())
        m.source_item_id = source_ids_[sequence_.index()];
      if (p.task == "BUILD_TOWER")
      {
        m.expected_layers_bottom_to_top.assign(p.objects.begin(), p.objects.begin() + sequence_.index() + 1);
        if (m.object == "top200")
          m.target_up_color = p.top;
      }
    }
    m.stage = override_stage.empty() ? nvwa::materialStageName(sequence_.phase()) : override_stage;
    m.diagnostic_only = true;
    m.execution_authorized = false;
    m.reason = sequence_.reason();
    if (record && !checkpoint(m.stage))
    {
      m.stage = "FAULT_STOP_UNCONFIRMED";
      m.reason = "CHECKPOINT_WRITE_FAILED";
    }
    status_->publish(m);
  }
  void finish(bool ok, std_msgs::msg::Header first = {})
  {
    const auto &p = sequence_.plan();
    if (!p.sequence)
      return;
    if (!checkpoint(ok ? "DONE" : "FAULT_STOP_UNCONFIRMED"))
      ok = false;
    Terminal m;
    m.header.stamp = now();
    m.header.frame_id = "map";
    m.first_evidence_header = first;
    m.first_evidence_header.frame_id = "map";
    if (ok)
    {
      m.action_completion_header.frame_id = "map";
      m.action_completion_header.stamp = rclcpp::Time(int64_t(std::llround(sequence_.releaseStamp() * 1e9)), get_clock()->get_clock_type());
    }
    m.sequence = p.sequence;
    m.world_revision = p.world_revision;
    m.identity = p.identity;
    m.task = p.task;
    m.target_id = p.target_id;
    m.healthy = ok;
    m.completed = ok;
    m.hardware_confirmed = ok;
    m.vision_confirmed = ok;
    m.actuator_stopped = ok;
    m.empty_tool_confirmed = ok;
    terminal_->publish(m);
    waiting_ref_ = false;
    if (ok)
    {
      publish("DONE", false);
      sequence_.consume();
    }
    else
    {
      latched_ = true;
      publish("FAULT_STOP_UNCONFIRMED", false);
    }
  }
  void changed()
  {
    if (sequence_.phase() == nvwa::MaterialStage::Fault)
    {
      finish(false);
      return;
    }
    if (sequence_.phase() != nvwa::MaterialStage::Done)
    {
      publish();
      return;
    }
    if (sequence_.plan().task == "BUILD_TOWER")
    {
      waiting_ref_ = true;
      ref_deadline_ = steady() + timeout_;
      publish("WAIT_COMMITTED_REFERENCE");
    }
    else
    {
      std_msgs::msg::Header first;
      first.frame_id = "map";
      first.stamp = rclcpp::Time(int64_t(std::llround(sequence_.firstEvidence() * 1e9)), get_clock()->get_clock_type());
      finish(true, first);
    }
  }
  void stop()
  {
    if (!enabled_ || latched_)
      return;
    latched_ = true;
    selection_.reset();
    if (sequence_.active() || waiting_ref_)
    {
      sequence_.cancel();
      finish(false);
    }
  }
  std::unique_ptr<nvwa::MaterialCheckpointJournal> journal_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr checkpoint_pub_;
  bool require_binding_ = false, auto_plan_ = false;
  std::vector<std::string> source_ids_;
  nvwa_interfaces::msg::MaterialTargetAlignment::ConstSharedPtr binding_value_;
  rclcpp::Subscription<nvwa_interfaces::msg::MaterialTargetAlignment>::SharedPtr binding_;
  bool enabled_ = false, latched_ = false, waiting_ref_ = false;
  double timeout_, total_, ref_deadline_ = 0;
  nvwa::MaterialSequence sequence_;
  std::optional<Selection> selection_;
  Health::ConstSharedPtr health_snapshot_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::Publisher<Terminal>::SharedPtr terminal_;
  rclcpp::Subscription<Selection>::SharedPtr selected_;
  rclcpp::Subscription<Health>::SharedPtr health_;
  rclcpp::Subscription<Plan>::SharedPtr plans_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_;
  rclcpp::Subscription<Evidence>::SharedPtr evidence_;
  rclcpp::Subscription<Tower>::SharedPtr refs_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr faults_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<MaterialAdapter>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("br_material_task_adapter"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
