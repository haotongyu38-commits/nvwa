#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
namespace nvwa {
enum class MustikaStage {Idle,Approach,Align,Grasp,Lift,Transport,Place,Release,Verify,Done,Fault};
inline const char* mustikaStageName(MustikaStage p){
  switch(p){
    case MustikaStage::Idle:return "IDLE";case MustikaStage::Approach:return "APPROACH";
    case MustikaStage::Align:return "ALIGN";case MustikaStage::Grasp:return "GRASP";
    case MustikaStage::Lift:return "LIFT";case MustikaStage::Transport:return "TRANSPORT";
    case MustikaStage::Place:return "PLACE";case MustikaStage::Release:return "RELEASE";
    case MustikaStage::Verify:return "VERIFY";case MustikaStage::Done:return "DONE";
    default:return "FAULT";
  }
}
struct MustikaTask {
  uint64_t sequence=0;
  std::string operation_id,destination_id;
  std::array<double,3> destination_min{},destination_max{};
  double radius_m=0;
};
struct MustikaFeedback {
  uint64_t sequence=0;std::string operation_id;
  uint32_t stage_sequence=0;std::string stage;
  double stamp=0;
  bool healthy=false,completed=false,confirmed=false,stopped=false;
  bool possession_known=false,holding=false;
};
struct MustikaPlacement {
  uint64_t sequence=0;std::string operation_id,destination_id;
  double stamp=0,first_stamp=0,confidence=0,radius_m=0;
  std::array<double,3> center{};
  bool independently_verified=false;
};
// Pure task contract, no command output. Faults are latched until an explicit
// external recovery; a task carrying material must never auto-resume.
class MustikaSequence {
public:
  bool start(const MustikaTask& t,double ros,double steady,double stage_timeout,double overall_timeout){
    if(phase_!=MustikaStage::Idle||!t.sequence||t.sequence<=last_sequence_||
       t.operation_id.empty()||t.destination_id.empty()||!std::isfinite(t.radius_m)||
       t.radius_m<.03||t.radius_m>.25||!std::isfinite(ros)||ros<=0||
       !std::isfinite(steady)||!std::isfinite(stage_timeout)||stage_timeout<=0||
       !std::isfinite(overall_timeout)||overall_timeout<stage_timeout||
       !std::isfinite(steady+overall_timeout))return false;
    for(int i=0;i<3;++i)if(!std::isfinite(t.destination_min[i])||
       !std::isfinite(t.destination_max[i])||t.destination_max[i]-t.destination_min[i]<=2*t.radius_m)return false;
    task_=t;last_sequence_=t.sequence;last_ros_=ros;last_steady_=steady;
    overall_deadline_=steady+overall_timeout;timeout_=stage_timeout;
    holding_=false;possession_known_=false;stage_seq_=0;release_stamp_=first_evidence_=0;reason_.clear();
    advance(MustikaStage::Approach,ros,steady);return true;
  }
  bool feedback(const MustikaFeedback& f,double ros,double steady){
    if(!tick(ros,steady)||f.sequence!=task_.sequence||f.operation_id!=task_.operation_id||
       f.stage_sequence!=stage_seq_||f.stage!=mustikaStageName(phase_)||
       !fresh(f.stamp,ros)||f.stamp<=stage_ros_||f.stamp<=last_feedback_)return false;
    last_feedback_=f.stamp;
    if(!f.healthy){fault("CONTROLLER_FAULT",true);return false;}
    possession_known_=f.possession_known;
    if(f.possession_known)holding_=f.holding;
    const bool carrying=phase_==MustikaStage::Lift||phase_==MustikaStage::Transport||phase_==MustikaStage::Place;
    if(carrying&&(!f.possession_known||!f.holding)){fault("POSSESSION_LOST_OR_UNKNOWN",true);return false;}
    if(phase_==MustikaStage::Verify&&(!f.possession_known||f.holding)){fault("RELEASE_STATE_CONFLICT",true);return false;}
    if(!f.completed||!f.confirmed||!f.stopped||!f.possession_known)return false;
    switch(phase_){
      case MustikaStage::Approach:
        if(f.holding){fault("UNEXPECTED_POSSESSION",true);return false;}
        advance(MustikaStage::Align,ros,steady);break;
      case MustikaStage::Align:
        if(f.holding){fault("UNEXPECTED_POSSESSION",true);return false;}
        advance(MustikaStage::Grasp,ros,steady);break;
      case MustikaStage::Grasp:
        if(!f.holding){fault("GRASP_NOT_CONFIRMED",true);return false;}
        advance(MustikaStage::Lift,ros,steady);break;
      case MustikaStage::Lift:advance(MustikaStage::Transport,ros,steady);break;
      case MustikaStage::Transport:advance(MustikaStage::Place,ros,steady);break;
      case MustikaStage::Place:advance(MustikaStage::Release,ros,steady);break;
      case MustikaStage::Release:
        if(f.holding){fault("RELEASE_NOT_CONFIRMED",true);return false;}
        release_stamp_=ros;advance(MustikaStage::Verify,ros,steady);break;
      default:return false;
    }
    return true;
  }
  bool observe(const MustikaPlacement& o,double ros,double steady){
    if(!tick(ros,steady)||phase_!=MustikaStage::Verify||o.sequence!=task_.sequence||
       o.operation_id!=task_.operation_id||o.destination_id!=task_.destination_id||
       !fresh(o.stamp,ros)||!std::isfinite(o.first_stamp)||o.first_stamp<=stage_ros_||
       o.first_stamp>o.stamp||o.stamp<=last_obs_)return false;
    if(last_obs_>stage_ros_&&o.stamp-last_obs_>.5)hits_=0;
    last_obs_=o.stamp;
    bool ok=o.independently_verified&&std::isfinite(o.confidence)&&o.confidence>=.8&&o.confidence<=1&&
       std::isfinite(o.radius_m)&&std::abs(o.radius_m-task_.radius_m)<=.005;
    for(int i=0;i<3;++i)ok=ok&&std::isfinite(o.center[i])&&
       o.center[i]-task_.radius_m>=task_.destination_min[i]&&
       o.center[i]+task_.radius_m<=task_.destination_max[i];
    if(!ok){hits_=0;first_evidence_=0;return false;}
    if(!hits_)first_evidence_=o.first_stamp;else first_evidence_=std::min(first_evidence_,o.first_stamp);
    if(++hits_<3)return false;
    phase_=MustikaStage::Done;reason_="POST_RELEASE_PLACEMENT_CONFIRMED";return true;
  }
  bool tick(double ros,double steady){
    if(!active())return false;
    if(!std::isfinite(ros)||!std::isfinite(steady)||ros<last_ros_||steady<last_steady_||
       steady>=stage_deadline_||steady>=overall_deadline_){
      fault("TIMEOUT_OR_CLOCK_FAULT",true);return false;
    }
    last_ros_=ros;last_steady_=steady;return true;
  }
  void cancel(){if(active())fault("CANCELLED_STOP_UNCONFIRMED",true);}
  bool consume(){if(phase_!=MustikaStage::Done)return false;phase_=MustikaStage::Idle;return true;}
  bool active()const{return phase_!=MustikaStage::Idle&&phase_!=MustikaStage::Done&&phase_!=MustikaStage::Fault;}
  MustikaStage phase()const{return phase_;}
  uint32_t stageSequence()const{return stage_seq_;}
  const MustikaTask& task()const{return task_;}
  const std::string& reason()const{return reason_;}
  double releaseStamp()const{return release_stamp_;}
  double firstEvidence()const{return first_evidence_;}
  bool holding()const{return holding_;}
  bool possessionKnown()const{return possession_known_;}
private:
  static bool fresh(double t,double now){return std::isfinite(t)&&t>0&&t<=now&&now-t<=.5;}
  void advance(MustikaStage p,double ros,double steady){
    phase_=p;++stage_seq_;stage_ros_=ros;stage_deadline_=steady+timeout_;
    last_feedback_=last_obs_=ros;hits_=0;
  }
  void fault(const char* why,bool unknown){phase_=MustikaStage::Fault;reason_=why;if(unknown)possession_known_=false;}
  MustikaTask task_;MustikaStage phase_=MustikaStage::Idle;
  uint64_t last_sequence_=0;uint32_t stage_seq_=0;unsigned hits_=0;
  bool holding_=false,possession_known_=false;
  double stage_ros_=0,stage_deadline_=0,overall_deadline_=0,timeout_=0,last_ros_=0,last_steady_=0,last_feedback_=0,last_obs_=0;
  double release_stamp_=0,first_evidence_=0;
  std::string reason_;
};
}
