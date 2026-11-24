#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/top_flip_plan.hpp>
#include <nvwa_interfaces/msg/flip_stage_status.hpp>
#include <nvwa_interfaces/msg/flip_stage_feedback.hpp>
#include <nvwa_interfaces/msg/mission_directive.hpp>
#include <nvwa_interfaces/msg/mission_ack.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <nvwa_common/flip_sequence.hpp>
#include <Eigen/Geometry>
#include <chrono>
#include <map>
#include <optional>
#include <memory>
using Plan=nvwa_interfaces::msg::TopFlipPlan;
using Status=nvwa_interfaces::msg::FlipStageStatus;
using Feedback=nvwa_interfaces::msg::FlipStageFeedback;
using Directive=nvwa_interfaces::msg::MissionDirective;
using State=nvwa_interfaces::msg::TowerState;
using Ack=nvwa_interfaces::msg::MissionAck;
using Phase=nvwa::FlipPhase;
class FlipShadow final:public rclcpp::Node{
public:
  FlipShadow():Node("br_flip_shadow"){
    enabled_=declare_parameter<bool>("enable_shadow",false);
    timeout_=declare_parameter<double>("stage_timeout_s",5.);
    candidate_index_=declare_parameter<int>("diagnostic_candidate_index",-1);
    if(!std::isfinite(timeout_)||timeout_<=0||candidate_index_<-1)
      throw std::invalid_argument("Invalid shadow parameters");
    pub_=create_publisher<Status>("/br/diagnostics/flip_stage",10);
    refs_=create_subscription<State>("/br/tower/finished_reference",10,[this](State::ConstSharedPtr s){
      if(!s->verified||s->header.frame_id!="map"||s->tower_id<1||s->tower_id>8||
         s->site_id!=s->tower_id||s->state_version==0||!std::isfinite(s->confidence)||
         s->confidence<.8||s->confidence>1||s->layers_bottom_to_top.empty()||
         (s->top_orientation!="RED_UP"&&s->top_orientation!="BLUE_UP"))return;
      auto it=references_.find(s->tower_id);
      if(it!=references_.end()&&it->second.state_version>=s->state_version)return;
      references_[s->tower_id]=*s;
      if(active_&&id_.tower_id==s->tower_id&&id_.reference_version!=s->state_version)cancel();
    });
    directives_=create_subscription<Directive>("/br/mission/directives",10,[this](Directive::ConstSharedPtr d){
      if(!enabled_||fault_latched_||active_||d->operation!="REPAIR_TOWER"||
         d->sequence<=last_sequence_||d->source_event_id.empty()||!fresh(d->header))return;
      auto ref=references_.find(d->tower_id);if(ref==references_.end())return;
      id_={d->sequence,ref->second.state_version,d->tower_id,d->source_event_id,ref->second.top_orientation};
      baseline_=ref->second;last_sequence_=d->sequence;active_=true;
      sequence_=nvwa::FlipSequence{};received_at_=steady();
      directive_stamp_=rclcpp::Time(d->header.stamp,get_clock()->get_clock_type()).seconds();
    });
    plans_=create_subscription<Plan>("/br/vision/top_flip_candidates",10,[this](Plan::ConstSharedPtr p){onPlan(*p);});
    feedback_=create_subscription<Feedback>("/br/diagnostics/flip_stage_feedback",10,[this](Feedback::ConstSharedPtr f){
      if(!active_||!fresh(f->header)||!sequence_.running())return;
      if(rclcpp::Time(f->header.stamp,get_clock()->get_clock_type()).seconds()<=stage_ros_stamp_)return;
      if(f->phase!=phaseName(sequence_.phase()))return;
      nvwa::FlipStageFeedback fb{{f->mission_sequence,f->reference_version,f->tower_id,f->operation_id,f->target_up_color},
        f->stage_sequence,sequence_.phase(),f->healthy,f->completed,f->confirmed};
      auto previous=sequence_.phase();sequence_.feedback(fb,steady());
      if(previous!=sequence_.phase())publish();
    });
    observed_=create_subscription<State>("/br/tower/observed",10,[this](State::ConstSharedPtr s){
      if(!active_||sequence_.phase()!=Phase::Verify||s->tower_id!=id_.tower_id||
         s->site_id!=id_.tower_id||s->header.frame_id!="map"||!fresh(s->header))return;
      const double stamp=rclcpp::Time(s->header.stamp,get_clock()->get_clock_type()).seconds();
      const double first=rclcpp::Time(s->first_evidence_header.stamp,get_clock()->get_clock_type()).seconds();
      if(s->first_evidence_header.frame_id!="map"||first<=stage_ros_stamp_||first>stamp||stamp<=last_observation_ros_)return;
      const double age=now().seconds()-stamp;
      if(age<0||age>.5)return;
      last_observation_ros_=stamp;
      const double t=steady();
      const bool good=s->verified&&std::isfinite(s->confidence)&&s->confidence>=.8&&s->confidence<=1;
      const bool match=s->layers_bottom_to_top==baseline_.layers_bottom_to_top&&s->top_orientation==id_.target_color;
      auto previous=sequence_.phase();
      sequence_.observe(id_,t-age,t,good,match);
      if(previous!=sequence_.phase())publish();
    });
    acks_=create_subscription<Ack>("/br/mission/ack",10,[this](Ack::ConstSharedPtr a){
      if(active_&&a->operation=="REPAIR_TOWER"&&a->sequence==id_.sequence)cancel();
    });
    faults_=create_subscription<std_msgs::msg::String>("/br/mission/fault",10,[this](std_msgs::msg::String::ConstSharedPtr){
      fault_latched_=true;cancel();
    });
    timer_=create_wall_timer(std::chrono::milliseconds(50),[this]{
      if(!active_)return;
      if(sequence_.phase()==Phase::Idle&&steady()-received_at_>=timeout_){cancel();return;}
      auto previous=sequence_.phase();sequence_.tick(steady());
      if(previous!=sequence_.phase())publish();
    });
  }
private:
  static double steady(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
  bool fresh(const std_msgs::msg::Header& h){
    if(h.stamp.sec<0||h.stamp.nanosec>=1000000000u||(h.stamp.sec==0&&h.stamp.nanosec==0))return false;
    const double age=(now()-rclcpp::Time(h.stamp,get_clock()->get_clock_type())).seconds();
    return age>=0&&age<=.5;
  }
  static const char* phaseName(Phase p){
    switch(p){
      case Phase::Idle:return "IDLE";case Phase::Align:return "ALIGN";case Phase::Grasp:return "GRASP";
      case Phase::Lift:return "LIFT";case Phase::Rotate:return "ROTATE";case Phase::Place:return "PLACE";
      case Phase::Release:return "RELEASE";case Phase::Verify:return "VERIFY";case Phase::Done:return "DONE";
      case Phase::Fault:return "FAULT";
    }return "UNKNOWN";
  }
  static bool validPose(const geometry_msgs::msg::Pose& p){
    const auto& q=p.orientation;const auto& t=p.position;
    Eigen::Quaterniond r(q.w,q.x,q.y,q.z);
    return r.coeffs().allFinite()&&std::abs(r.norm()-1)<.01&&Eigen::Vector3d(t.x,t.y,t.z).allFinite();
  }
  void onPlan(const Plan& p){
    if(!active_||sequence_.phase()!=Phase::Idle||!p.geometry_valid||p.execution_authorized||
       p.header.frame_id!="map"||!fresh(p.header)||p.mission_sequence!=id_.sequence||
       p.reference_version!=id_.reference_version||p.operation_id!=id_.operation_id||
       p.tower_id!=id_.tower_id||p.target_up_color!=id_.target_color||
       rclcpp::Time(p.header.stamp,get_clock()->get_clock_type()).seconds()<=directive_stamp_||
       !validPose(p.current_object_pose_map)||p.candidates.empty())return;
    if(candidate_index_<0&&p.candidates.size()!=1)return;
    size_t i=candidate_index_<0?0:static_cast<size_t>(candidate_index_);
    if(i>=p.candidates.size())return;
    const auto& c=p.candidates[i];
    Eigen::Vector3d axis(c.axis_map.x,c.axis_map.y,c.axis_map.z);
    if(!validPose(c.target_object_pose_map)||!axis.allFinite()||!std::isfinite(c.angle_rad)||
       (c.angle_rad>1e-7&&std::abs(axis.norm()-1)>.01))return;
    if(sequence_.start(id_,c.angle_rad,steady(),timeout_)){candidate_=c;publish();}
  }
  void publish(const std::string& override_reason=""){
    Status s;s.header.stamp=now();s.header.frame_id="map";
    s.mission_sequence=id_.sequence;s.reference_version=id_.reference_version;s.tower_id=id_.tower_id;
    s.operation_id=id_.operation_id;s.target_up_color=id_.target_color;
    s.stage_sequence=sequence_.stageSequence();s.phase=override_reason.empty()?phaseName(sequence_.phase()):"FAULT";
    s.candidate=candidate_;s.diagnostic_only=true;s.reason=override_reason.empty()?sequence_.reason():override_reason;
    stage_ros_stamp_=now().seconds();last_observation_ros_=stage_ros_stamp_;pub_->publish(s);
    if(s.phase=="DONE"||s.phase=="FAULT")active_=false;
  }
  void cancel(){
    if(!active_)return;
    sequence_.cancel();publish("SHADOW_CANCELLED_OR_NO_PLAN");
  }
  bool enabled_=false,active_=false,fault_latched_=false;
  int candidate_index_=-1;
  double timeout_=5,received_at_=0,directive_stamp_=0,stage_ros_stamp_=0,last_observation_ros_=0;
  uint64_t last_sequence_=0;
  nvwa::RepairIdentity id_;
  nvwa::FlipSequence sequence_;
  nvwa_interfaces::msg::TopFlipCandidate candidate_;
  State baseline_;std::map<int,State> references_;
  rclcpp::Publisher<Status>::SharedPtr pub_;
  rclcpp::Subscription<State>::SharedPtr refs_,observed_;
  rclcpp::Subscription<Directive>::SharedPtr directives_;
  rclcpp::Subscription<Plan>::SharedPtr plans_;
  rclcpp::Subscription<Feedback>::SharedPtr feedback_;
  rclcpp::Subscription<Ack>::SharedPtr acks_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr faults_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<FlipShadow>());}
  catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("br_flip_shadow"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
