#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/top_flip_plan.hpp>
#include <nvwa_interfaces/msg/flip_stage_status.hpp>
#include <nvwa_interfaces/msg/flip_stage_feedback.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_interfaces/msg/mission_ack.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <nvwa_common/flip_sequence.hpp>
#include <nvwa_common/repair_event_gate.hpp>
#include <nvwa_interfaces/msg/main_task_status.hpp>
#include <nvwa_interfaces/msg/main_task_feedback.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <nvwa_interfaces/msg/eight_tower_world.hpp>
#include <Eigen/Geometry>
#include <chrono>
#include <map>
#include <optional>
#include <memory>
using Plan = nvwa_interfaces::msg::TopFlipPlan;
using Status = nvwa_interfaces::msg::FlipStageStatus;
using Feedback = nvwa_interfaces::msg::FlipStageFeedback;
using Directive = nvwa_interfaces::msg::MissionDirective;
using State = nvwa_interfaces::msg::TowerState;
using Ack = nvwa_interfaces::msg::MissionAck;
using Phase = nvwa::FlipPhase;
using Selection = nvwa_interfaces::msg::MainTaskStatus;
using Terminal = nvwa_interfaces::msg::MainTaskFeedback;
using Health = nvwa_interfaces::msg::LocalizationHealth;
using World = nvwa_interfaces::msg::EightTowerWorld;
class FlipShadow final : public rclcpp::Node
{
public:
  FlipShadow() : Node("br_flip_shadow")
  {
    enabled_ = declare_parameter<bool>("enable_shadow", false);
    bind_main_ = declare_parameter<bool>("bind_main_task", false);
    timeout_ = declare_parameter<double>("stage_timeout_s", 5.);
    candidate_index_ = declare_parameter<int>("diagnostic_candidate_index", -1);
    if (!std::isfinite(timeout_) || timeout_ <= 0 || candidate_index_ < -1)
      throw std::invalid_argument("Invalid shadow parameters");
    pub_ = create_publisher<Status>("/br/diagnostics/flip_stage", 10);
    refs_ = create_subscription<State>("/br/tower/finished_reference", 10, [this](State::ConstSharedPtr s)
                                       {
      if(!s->verified||s->header.frame_id!="map"||s->tower_id<1||s->tower_id>8||
         s->site_id!=s->tower_id||s->state_version==0||!std::isfinite(s->confidence)||
         s->confidence<.8||s->confidence>1||s->layers_bottom_to_top.empty()||
         (s->top_orientation!="RED_UP"&&s->top_orientation!="BLUE_UP"))return;
      auto it=references_.find(s->tower_id);
      if(it!=references_.end()&&it->second.state_version>=s->state_version)return;
      references_[s->tower_id]=*s;
      if(active_&&id_.tower_id==s->tower_id&&id_.reference_version!=s->state_version)cancel(); });
    terminal_ = create_publisher<Terminal>("/br/diagnostics/main_task_feedback", 10);
    health_ = create_subscription<Health>("/br/localization/health", 10, [this](Health::ConstSharedPtr m)
                                          { health_value_ = m; });
    world_ = create_subscription<World>("/br/world/eight_towers", 10, [this](World::ConstSharedPtr m)
                                        {
      if(m->header.frame_id=="map"&&fresh(m->header)&&(!world_value_||m->world_revision>=world_value_->world_revision))world_value_=m; });
    selection_sub_ = create_subscription<Selection>("/br/diagnostics/main_task_status", 10, [this](Selection::ConstSharedPtr m)
                                                    {
      const bool repair_selected=m->task=="REPAIR_TOWER"&&m->phase=="SELECTED";
      if(!enabled_||!bind_main_||fault_latched_){
        if(repair_selected)RCLCPP_WARN(get_logger(),"Repair selection rejected: shadow disabled, unbound, or fault-latched");
        return;
      }
      if(!fresh(m->header)||m->header.frame_id!="map"||!m->diagnostic_only||m->execution_authorized){
        if(repair_selected)RCLCPP_WARN(get_logger(),"Repair selection rejected: stale/non-map/non-diagnostic/authorized selection");
        return;
      }
      if(m->phase=="INTERRUPTED"||m->phase=="INTERRUPTED_STOP_UNCONFIRMED"||m->phase=="FAULT_OR_INTERRUPTED"){
        fault_latched_=true;cancel();return;
      }
      if(!repair_selected||!m->automatic_plan)return;
      if(active_){RCLCPP_WARN(get_logger(),"Repair selection rejected: another shadow operation is active");return;}
      if(m->sequence<=last_sequence_){RCLCPP_WARN(get_logger(),"Repair selection rejected: sequence is not increasing");return;}
      if(!healthy()){RCLCPP_WARN(get_logger(),"Repair selection rejected: localization health is stale/invalid");return;}
      if(!current(*m)){RCLCPP_WARN(get_logger(),"Repair selection rejected: world/reference/change event is not current");return;}
      const auto& ref=world_value_->finished_reference.at(size_t(m->target_id-1));
      selection_=*m;id_={m->sequence,m->reference_version,m->target_id,m->identity,m->target_up_color};
      baseline_=ref;last_sequence_=m->sequence;active_=true;sequence_=nvwa::FlipSequence{};
      received_at_=steady();directive_stamp_=seconds(m->header);release_stamp_=first_evidence_=0;
      RCLCPP_INFO(get_logger(),"Repair selection accepted: sequence=%s tower=%d reference=%s",
        std::to_string(id_.sequence).c_str(),id_.tower_id,std::to_string(id_.reference_version).c_str()); });
    directives_ = create_subscription<Directive>("/br/mission/directives", 10, [this](Directive::ConstSharedPtr d)
                                                 {
      if(bind_main_||!enabled_||fault_latched_||active_||d->operation!="REPAIR_TOWER"||
         d->sequence<=last_sequence_||d->source_event_id.empty()||!fresh(d->header))return;
      auto ref=references_.find(d->tower_id);if(ref==references_.end())return;
      id_={d->sequence,ref->second.state_version,d->tower_id,d->source_event_id,ref->second.top_orientation};
      baseline_=ref->second;last_sequence_=d->sequence;active_=true;
      sequence_=nvwa::FlipSequence{};received_at_=steady();
      directive_stamp_=rclcpp::Time(d->header.stamp,get_clock()->get_clock_type()).seconds(); });
    plans_ = create_subscription<Plan>("/br/vision/top_flip_candidates", 10, [this](Plan::ConstSharedPtr p)
                                       { onPlan(*p); });
    feedback_ = create_subscription<Feedback>("/br/diagnostics/flip_stage_feedback", 10, [this](Feedback::ConstSharedPtr f)
                                              {
      if(!active_||!fresh(f->header)||!sequence_.running())return;
      if(rclcpp::Time(f->header.stamp,get_clock()->get_clock_type()).seconds()<=stage_ros_stamp_)return;
      if(f->phase!=phaseName(sequence_.phase()))return;
      if(bind_main_){
        if(f->mission_sequence!=id_.sequence||f->reference_version!=id_.reference_version||f->tower_id!=id_.tower_id||f->operation_id!=id_.operation_id||f->target_up_color!=id_.target_color||f->stage_sequence!=sequence_.stageSequence())return;
        if(!healthy()){cancel();return;}
        if(f->healthy&&f->completed&&f->confirmed){
          if(!f->actuator_stopped||!f->possession_known)return;
          const bool should_hold=sequence_.phase()!=Phase::Align&&sequence_.phase()!=Phase::Release;
          if(f->holding!=should_hold){cancel();return;}
        }
      }
      nvwa::FlipStageFeedback fb{{f->mission_sequence,f->reference_version,f->tower_id,f->operation_id,f->target_up_color},
        f->stage_sequence,sequence_.phase(),f->healthy,f->completed,f->confirmed};
      auto previous=sequence_.phase();sequence_.feedback(fb,steady());
      if(previous!=sequence_.phase()){
        if(sequence_.phase()==Phase::Verify)release_stamp_=now().seconds();
        publish();
      } });
    observed_ = create_subscription<State>("/br/tower/observed", 10, [this](State::ConstSharedPtr s)
                                           {
      if(!active_||sequence_.phase()!=Phase::Verify||s->tower_id!=id_.tower_id||
         s->site_id!=id_.tower_id||s->header.frame_id!="map"||!fresh(s->header))return;
      const double stamp=rclcpp::Time(s->header.stamp,get_clock()->get_clock_type()).seconds();
      const double first=rclcpp::Time(s->first_evidence_header.stamp,get_clock()->get_clock_type()).seconds();
      if(s->first_evidence_header.frame_id!="map"||first<=stage_ros_stamp_||first>stamp||stamp<=last_observation_ros_)return;
      const double age=now().seconds()-stamp;
      if(age<0||age>.5)return;
      if(stamp-last_observation_ros_>.5)first_evidence_=0;
      last_observation_ros_=stamp;
      const double t=steady();
      const bool good=s->verified&&std::isfinite(s->confidence)&&s->confidence>=.8&&s->confidence<=1;
      const bool match=s->layers_bottom_to_top==baseline_.layers_bottom_to_top&&s->top_orientation==id_.target_color;
      if(!good||!match)first_evidence_=0;
      else if(!first_evidence_)first_evidence_=first;
      else first_evidence_=std::min(first_evidence_,first);
      auto previous=sequence_.phase();
      sequence_.observe(id_,t-age,t,good,match);
      if(previous!=sequence_.phase())publish(); });
    acks_ = create_subscription<Ack>("/br/mission/ack", 10, [this](Ack::ConstSharedPtr a)
                                     {
      if(!bind_main_&&active_&&a->operation=="REPAIR_TOWER"&&a->sequence==id_.sequence)cancel(); });
    faults_ = create_subscription<std_msgs::msg::String>("/br/mission/fault", 10, [this](std_msgs::msg::String::ConstSharedPtr)
                                                         {
      fault_latched_=true;cancel(); });
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]
                               {
      if(!active_)return;
      if(bind_main_&&(!healthy()||!selection_||(sequence_.phase()==Phase::Idle&&!current(*selection_)))){cancel();return;}
      if(sequence_.phase()==Phase::Idle&&steady()-received_at_>=timeout_){cancel();return;}
      auto previous=sequence_.phase();sequence_.tick(steady());
      if(previous!=sequence_.phase())publish(); });
  }

private:
  static double seconds(const std_msgs::msg::Header &h) { return double(h.stamp.sec) + h.stamp.nanosec * 1e-9; }
  bool healthy() { return health_value_ && health_value_->header.frame_id == "map" && fresh(health_value_->header) && health_value_->odom_valid && health_value_->global_pose_valid; }
  bool current(const Selection &m)
  {
    if (!nvwa::validRepairRecipe(m.target_id, m.reference_version, m.change_event_version, m.repair_action, m.identity, m.target_up_color) ||
        !world_value_ || !fresh(world_value_->header) || world_value_->world_revision < m.world_revision)
      return false;
    const size_t i = m.target_id - 1;
    const auto &a = world_value_->finished_reference[i];
    const auto &b = world_value_->observed[i];
    auto fact = [](const auto &t)
    { return nvwa::TowerFact{t.tower_id, t.site_id, t.state_version, seconds(t.header), t.confidence, t.top_orientation, t.layers_bottom_to_top, t.verified}; };
    return world_value_->reference_exists[i] && world_value_->observed_fresh[i] && world_value_->unresolved_change[i] &&
           a.header.frame_id == "map" && b.header.frame_id == "map" && fresh(b.header) && a.state_version == m.reference_version &&
           world_value_->change_event_version[i] == m.change_event_version && a.top_orientation == m.target_up_color &&
           nvwa::repairSuggestion(fact(a), fact(b), true, true) == m.repair_action;
  }
  void terminal(bool ok)
  {
    if (!bind_main_ || !selection_)
      return;
    Terminal m;
    m.header.stamp = now();
    m.header.frame_id = "map";
    m.sequence = selection_->sequence;
    m.world_revision = selection_->world_revision;
    m.identity = selection_->identity;
    m.task = selection_->task;
    m.target_id = selection_->target_id;
    m.first_evidence_header.frame_id = m.action_completion_header.frame_id = "map";
    ok = ok && release_stamp_ > directive_stamp_ && first_evidence_ > release_stamp_ && first_evidence_ <= now().seconds();
    if (ok)
    {
      m.action_completion_header.stamp = rclcpp::Time(int64_t(std::llround(release_stamp_ * 1e9)), get_clock()->get_clock_type());
      m.first_evidence_header.stamp = rclcpp::Time(int64_t(std::llround(first_evidence_ * 1e9)), get_clock()->get_clock_type());
    }
    m.healthy = m.completed = m.hardware_confirmed = m.vision_confirmed = m.actuator_stopped = m.empty_tool_confirmed = ok;
    terminal_->publish(m);
    selection_.reset();
    if (!ok)
      fault_latched_ = true;
  }
  static double steady() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
  bool fresh(const std_msgs::msg::Header &h)
  {
    if (h.stamp.sec < 0 || h.stamp.nanosec >= 1000000000u || (h.stamp.sec == 0 && h.stamp.nanosec == 0))
      return false;
    const double age = (now() - rclcpp::Time(h.stamp, get_clock()->get_clock_type())).seconds();
    return age >= 0 && age <= .5;
  }
  static const char *phaseName(Phase p)
  {
    switch (p)
    {
    case Phase::Idle:
      return "IDLE";
    case Phase::Align:
      return "ALIGN";
    case Phase::Grasp:
      return "GRASP";
    case Phase::Lift:
      return "LIFT";
    case Phase::Rotate:
      return "ROTATE";
    case Phase::Place:
      return "PLACE";
    case Phase::Release:
      return "RELEASE";
    case Phase::Verify:
      return "VERIFY";
    case Phase::Done:
      return "DONE";
    case Phase::Fault:
      return "FAULT";
    }
    return "UNKNOWN";
  }
  static bool validPose(const geometry_msgs::msg::Pose &p)
  {
    const auto &q = p.orientation;
    const auto &t = p.position;
    Eigen::Quaterniond r(q.w, q.x, q.y, q.z);
    return r.coeffs().allFinite() && std::abs(r.norm() - 1) < .01 && Eigen::Vector3d(t.x, t.y, t.z).allFinite();
  }
  void onPlan(const Plan &p)
  {
    auto reject = [&](const char *reason)
    { RCLCPP_WARN(get_logger(), "Flip plan rejected: %s", reason); };
    RCLCPP_INFO(get_logger(), "Flip plan received: sequence=%s tower=%d frame=%s candidates=%zu",
                std::to_string(p.mission_sequence).c_str(), p.tower_id, p.header.frame_id.c_str(), p.candidates.size());
    if (!active_)
    {
      reject("NO_ACTIVE_REPAIR_SELECTION");
      return;
    }
    if (sequence_.phase() != Phase::Idle)
    {
      reject("SEQUENCE_NOT_IDLE");
      return;
    }
    if (!p.geometry_valid)
    {
      reject("GEOMETRY_NOT_VALID");
      return;
    }
    if (p.execution_authorized)
    {
      reject("SHADOW_PLAN_MARKED_EXECUTABLE");
      return;
    }
    if (p.header.frame_id != "map")
    {
      reject("PLAN_NOT_IN_MAP_FRAME");
      return;
    }
    if (!fresh(p.header))
    {
      reject("STALE_PLAN_HEADER");
      return;
    }
    if (p.mission_sequence != id_.sequence || p.reference_version != id_.reference_version ||
        p.operation_id != id_.operation_id || p.tower_id != id_.tower_id || p.target_up_color != id_.target_color)
    {
      reject("PLAN_IDENTITY_MISMATCH");
      return;
    }
    if (rclcpp::Time(p.header.stamp, get_clock()->get_clock_type()).seconds() <= directive_stamp_)
    {
      reject("PLAN_NOT_NEWER_THAN_SELECTION");
      return;
    }
    if (!validPose(p.current_object_pose_map))
    {
      reject("INVALID_CURRENT_OBJECT_POSE");
      return;
    }
    if (p.candidates.empty())
    {
      reject("NO_FLIP_CANDIDATES");
      return;
    }
    if (candidate_index_ < 0 && p.candidates.size() != 1)
    {
      reject("CANDIDATE_NOT_UNIQUE");
      return;
    }
    const size_t i = candidate_index_ < 0 ? 0 : static_cast<size_t>(candidate_index_);
    if (i >= p.candidates.size())
    {
      reject("CANDIDATE_INDEX_OUT_OF_RANGE");
      return;
    }
    const auto &c = p.candidates[i];
    Eigen::Vector3d axis(c.axis_map.x, c.axis_map.y, c.axis_map.z);
    if (!validPose(c.target_object_pose_map))
    {
      const auto &q = c.target_object_pose_map.orientation;
      const auto &t = c.target_object_pose_map.position;
      const double q_norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
      RCLCPP_WARN(get_logger(), "Candidate pose invalid: q=(%.6f,%.6f,%.6f,%.6f) norm=%.6f t=(%.6f,%.6f,%.6f)",
                  q.x, q.y, q.z, q.w, q_norm, t.x, t.y, t.z);
      reject("TARGET_OBJECT_POSE_INVALID");
      return;
    }
    if (!axis.allFinite())
    {
      reject("ROTATION_AXIS_NONFINITE");
      return;
    }
    if (!std::isfinite(c.angle_rad))
    {
      reject("ROTATION_ANGLE_NONFINITE");
      return;
    }
    const double axis_norm = axis.norm();
    if (c.angle_rad > 1e-7 && std::abs(axis_norm - 1) > .01)
    {
      RCLCPP_WARN(get_logger(), "Candidate axis invalid: axis=(%.6f,%.6f,%.6f) norm=%.6f angle=%.6f",
                  axis.x(), axis.y(), axis.z(), axis_norm, c.angle_rad);
      reject("ROTATION_AXIS_NOT_UNIT");
      return;
    }
    if (bind_main_)
    {
      if (!selection_)
      {
        reject("MISSING_MAIN_SELECTION");
        return;
      }
      if (!healthy())
      {
        reject("LOCALIZATION_HEALTH_INVALID");
        return;
      }
      if (!current(*selection_))
      {
        reject("WORLD_REFERENCE_CHANGED");
        return;
      }
      if (!c.static_grasp_screen_passed)
      {
        reject("STATIC_GRASP_SCREEN_FAILED");
        return;
      }
      if (!nvwa::repairAngleMatches(selection_->repair_action, c.angle_rad))
      {
        reject("REPAIR_ANGLE_MISMATCH");
        return;
      }
    }
    if (sequence_.start(id_, c.angle_rad, steady(), timeout_))
    {
      candidate_ = c;
      publish();
      RCLCPP_INFO(get_logger(), "Flip ALIGN started: sequence=%s stage=%u angle=%.6f",
                  std::to_string(id_.sequence).c_str(), sequence_.stageSequence(), c.angle_rad);
    }
    else
      reject("SEQUENCE_START_REJECTED");
  }
  void publish(const std::string &override_reason = "")
  {
    Status s;
    s.header.stamp = now();
    s.header.frame_id = "map";
    s.mission_sequence = id_.sequence;
    s.reference_version = id_.reference_version;
    s.tower_id = id_.tower_id;
    s.operation_id = id_.operation_id;
    s.target_up_color = id_.target_color;
    s.stage_sequence = sequence_.stageSequence();
    s.phase = override_reason.empty() ? phaseName(sequence_.phase()) : "FAULT";
    s.candidate = candidate_;
    s.diagnostic_only = true;
    s.reason = override_reason.empty() ? sequence_.reason() : override_reason;
    stage_ros_stamp_ = now().seconds();
    last_observation_ros_ = stage_ros_stamp_;
    pub_->publish(s);
    if (s.phase == "DONE" || s.phase == "FAULT")
    {
      active_ = false;
      terminal(s.phase == "DONE");
    }
  }
  void cancel()
  {
    if (!active_)
      return;
    sequence_.cancel();
    publish("SHADOW_CANCELLED_OR_NO_PLAN");
  }
  bool bind_main_ = false;
  double release_stamp_ = 0, first_evidence_ = 0;
  std::optional<Selection> selection_;
  Health::ConstSharedPtr health_value_;
  World::ConstSharedPtr world_value_;
  rclcpp::Publisher<Terminal>::SharedPtr terminal_;
  rclcpp::Subscription<Selection>::SharedPtr selection_sub_;
  rclcpp::Subscription<Health>::SharedPtr health_;
  rclcpp::Subscription<World>::SharedPtr world_;
  bool enabled_ = false, active_ = false, fault_latched_ = false;
  int candidate_index_ = -1;
  double timeout_ = 5, received_at_ = 0, directive_stamp_ = 0, stage_ros_stamp_ = 0, last_observation_ros_ = 0;
  uint64_t last_sequence_ = 0;
  nvwa::RepairIdentity id_;
  nvwa::FlipSequence sequence_;
  nvwa_interfaces::msg::TopFlipCandidate candidate_;
  State baseline_;
  std::map<int, State> references_;
  rclcpp::Publisher<Status>::SharedPtr pub_;
  rclcpp::Subscription<State>::SharedPtr refs_, observed_;
  rclcpp::Subscription<Directive>::SharedPtr directives_;
  rclcpp::Subscription<Plan>::SharedPtr plans_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_;
  rclcpp::Subscription<Ack>::SharedPtr acks_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr faults_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<FlipShadow>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("br_flip_shadow"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
