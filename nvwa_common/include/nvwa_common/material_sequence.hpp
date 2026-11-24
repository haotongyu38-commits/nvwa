#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>
namespace nvwa {
enum class MaterialStage {Idle,Acquire,Align,Grasp,Carry,Place,Release,Verify,Done,Fault};
inline const char* materialStageName(MaterialStage s){
  switch(s){
    case MaterialStage::Idle:return "IDLE";case MaterialStage::Acquire:return "ACQUIRE";
    case MaterialStage::Align:return "ALIGN";case MaterialStage::Grasp:return "GRASP";
    case MaterialStage::Carry:return "CARRY";case MaterialStage::Place:return "PLACE";
    case MaterialStage::Release:return "RELEASE";case MaterialStage::Verify:return "VERIFY";
    case MaterialStage::Done:return "DONE";default:return "FAULT";
  }
}
struct MaterialPlan {
  uint64_t sequence=0,world_revision=0;
  std::string identity,task,operation_id,rule_id,top;
  int target_id=-1;
  std::vector<std::string> objects;
};
struct MaterialFeedback {
  uint64_t sequence=0;
  std::string operation_id,stage,object;
  uint32_t stage_sequence=0;
  double stamp=0,evidence_stamp=0;
  bool healthy=false,completed=false,confirmed=false,stopped=false;
  bool possession_known=false,holding=false,target_bound=false;
};
struct MaterialEvidence {
  uint64_t sequence=0;
  std::string operation_id,object;
  uint32_t stage_sequence=0;
  int target_id=-1;
  double stamp=0,first_stamp=0;
  bool independently_verified=false,destination_verified=false;
};
class MaterialSequence {
public:
  bool start(const MaterialPlan& p,double ros,double steady,double timeout,double total){
    if(phase_!=MaterialStage::Idle||!p.sequence||p.sequence<=last_sequence_||!p.world_revision||
       p.identity.empty()||p.operation_id.empty()||p.target_id<0||p.objects.empty()||
       p.objects.size()>3||!std::isfinite(ros)||ros<=0||!std::isfinite(steady)||
       !std::isfinite(timeout)||timeout<=0||!std::isfinite(total)||total<timeout||
       !std::isfinite(steady+total))return false;
    for(const auto& o:p.objects)if(o!="block350_red"&&o!="block350_blue"&&o!="top200")return false;
    if(p.task=="BUILD_TOWER"){
      if(p.target_id<1||p.target_id>8||p.rule_id.empty()||p.objects.back()!="top200"||
         (p.top!="RED_UP"&&p.top!="BLUE_UP"))return false;
      for(size_t i=0;i+1<p.objects.size();++i)if(p.objects[i]=="top200")return false;
    }else if(p.task!="TRANSFER"||p.objects.size()!=1)return false;
    verified_placement_stamps_.clear();failed_from_=MaterialStage::Idle;
    plan_=p;last_sequence_=p.sequence;index_=0;stage_sequence_=0;timeout_=timeout;
    last_ros_=ros;last_steady_=steady;deadline_=steady+total;release_stamp_=first_evidence_=0;
    reason_.clear();advance(MaterialStage::Acquire,ros,steady);return true;
  }
  bool tick(double ros,double steady){
    if(!active())return false;
    if(!std::isfinite(ros)||!std::isfinite(steady)||ros<last_ros_||steady<last_steady_||
       steady>=deadline_||steady>=stage_deadline_){fail("TIMEOUT_OR_CLOCK_FAULT");return false;}
    last_ros_=ros;last_steady_=steady;return true;
  }
  bool feedback(const MaterialFeedback& f,double ros,double steady){
    if(!tick(ros,steady)||f.sequence!=plan_.sequence||f.operation_id!=plan_.operation_id||
       f.stage_sequence!=stage_sequence_||f.stage!=materialStageName(phase_)||f.object!=object()||
       !fresh(f.stamp,ros)||f.stamp<=stage_ros_||f.stamp<=last_feedback_)return false;
    last_feedback_=f.stamp;
    if(!f.healthy){fail("HARDWARE_FAULT");return false;}
    if((phase_==MaterialStage::Carry||phase_==MaterialStage::Place)&&(!f.possession_known||!f.holding)){
      fail("MATERIAL_LOST_OR_UNKNOWN");return false;
    }
    if(phase_==MaterialStage::Verify&&(!f.possession_known||f.holding)){
      fail("RELEASE_STATE_CONFLICT");return false;
    }
    if(!f.completed||!f.confirmed||!f.stopped||!f.possession_known)return false;
    switch(phase_){
      case MaterialStage::Acquire:case MaterialStage::Align:
        if(f.holding){fail("UNEXPECTED_POSSESSION");return false;}
        // The adapter must bind the actual pose/Logo observation to this object
        // or destination, not simply acknowledge any visible Logo.
        if(!f.target_bound||!fresh(f.evidence_stamp,ros)||f.evidence_stamp<=stage_ros_||f.evidence_stamp>f.stamp)return false;
        advance(phase_==MaterialStage::Acquire?MaterialStage::Align:MaterialStage::Grasp,ros,steady);break;
      case MaterialStage::Grasp:
        if(!f.holding){fail("GRASP_NOT_CONFIRMED");return false;}
        advance(MaterialStage::Carry,ros,steady);break;
      case MaterialStage::Carry:advance(MaterialStage::Place,ros,steady);break;
      case MaterialStage::Place:advance(MaterialStage::Release,ros,steady);break;
      case MaterialStage::Release:
        if(f.holding){fail("RELEASE_NOT_CONFIRMED");return false;}
        release_stamp_=ros;advance(MaterialStage::Verify,ros,steady);break;
      default:return false;
    }
    return true;
  }
  bool observe(const MaterialEvidence& e,double ros,double steady){
    if(!tick(ros,steady)||phase_!=MaterialStage::Verify||e.sequence!=plan_.sequence||
       e.operation_id!=plan_.operation_id||e.stage_sequence!=stage_sequence_||
       e.object!=object()||e.target_id!=plan_.target_id||!fresh(e.stamp,ros)||
       !std::isfinite(e.first_stamp)||e.first_stamp<=release_stamp_||e.first_stamp>e.stamp||
       e.stamp<=last_observation_)return false;
    if(e.stamp-last_observation_>.5)hits_=0;
    last_observation_=e.stamp;
    if(!e.independently_verified||!e.destination_verified){hits_=0;first_evidence_=0;return false;}
    if(!hits_)first_evidence_=e.first_stamp;else first_evidence_=std::min(first_evidence_,e.first_stamp);
    if(++hits_<3)return false;
    verified_placement_stamps_.push_back(e.stamp);
    if(index_+1<plan_.objects.size()){++index_;advance(MaterialStage::Acquire,ros,steady);}
    else{phase_=MaterialStage::Done;reason_="PLACEMENT_SEQUENCE_CONFIRMED";}
    return true;
  }
  void cancel(){if(active())fail("CANCELLED_STOP_UNCONFIRMED");}
  bool consume(){if(phase_!=MaterialStage::Done)return false;phase_=MaterialStage::Idle;return true;}
  bool active()const{return phase_!=MaterialStage::Idle&&phase_!=MaterialStage::Done&&phase_!=MaterialStage::Fault;}
  MaterialStage phase()const{return phase_;}
  const MaterialPlan& plan()const{return plan_;}
  const std::vector<double>& verifiedPlacementStamps()const{return verified_placement_stamps_;}
  MaterialStage failedFrom()const{return failed_from_;}
  const std::string& object()const{return plan_.objects.at(index_);}
  uint32_t stageSequence()const{return stage_sequence_;}
  size_t index()const{return index_;}
  double releaseStamp()const{return release_stamp_;}
  double firstEvidence()const{return first_evidence_;}
  const std::string& reason()const{return reason_;}
private:
  static bool fresh(double t,double now){return std::isfinite(t)&&t>0&&t<=now&&now-t<=.5;}
  void advance(MaterialStage s,double ros,double steady){
    phase_=s;++stage_sequence_;stage_ros_=ros;stage_deadline_=steady+timeout_;
    last_feedback_=last_observation_=ros;hits_=0;first_evidence_=0;
  }
  void fail(const char* why){failed_from_=phase_;phase_=MaterialStage::Fault;reason_=why;}
  std::vector<double> verified_placement_stamps_;MaterialStage failed_from_=MaterialStage::Idle;
  MaterialPlan plan_;MaterialStage phase_=MaterialStage::Idle;uint64_t last_sequence_=0;
  uint32_t stage_sequence_=0;size_t index_=0;unsigned hits_=0;
  double timeout_=0,last_ros_=0,last_steady_=0,deadline_=0,stage_deadline_=0,stage_ros_=0,
    last_feedback_=0,last_observation_=0,release_stamp_=0,first_evidence_=0;
  std::string reason_;
};
}
