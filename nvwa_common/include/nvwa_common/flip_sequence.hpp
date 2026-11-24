#pragma once
#include <nvwa_common/flip_task_window.hpp>
#include <cmath>
#include <cstdint>
#include <string>
namespace nvwa {
// Offline sequencing contract. Not an actuator driver or permission to move.
enum class FlipPhase {Idle,Align,Grasp,Lift,Rotate,Place,Release,Verify,Done,Fault};
struct FlipStageFeedback {
  RepairIdentity identity;
  uint32_t stage_sequence=0;
  FlipPhase phase=FlipPhase::Idle;
  bool healthy=false, completed=false, confirmed=false;
};
class FlipSequence {
public:
  bool start(const RepairIdentity& id,double angle,double now,double stage_timeout){
    if(phase_!=FlipPhase::Idle||id.sequence==0||id.reference_version==0||
       id.tower_id<1||id.tower_id>8||id.operation_id.empty()||
       (id.target_color!="RED_UP"&&id.target_color!="BLUE_UP")||
       !std::isfinite(angle)||angle<0||angle>3.141592653589793+1e-8||
       !std::isfinite(now)||!std::isfinite(stage_timeout)||stage_timeout<=0||
       !std::isfinite(now+stage_timeout))return false;
    id_=id;timeout_=stage_timeout;angle_=angle;
    advance(angle<1e-7?FlipPhase::Verify:FlipPhase::Align,now);return true;
  }
  bool feedback(const FlipStageFeedback& f,double now){
    tick(now);
    if(!running()||phase_==FlipPhase::Verify||!matches(f.identity)||
       f.stage_sequence!=stage_sequence_||f.phase!=phase_)return false;
    if(!f.healthy){fail("STAGE_HARDWARE_FAULT");return false;}
    if(!f.completed||!f.confirmed)return false;
    switch(phase_){
      case FlipPhase::Align:advance(FlipPhase::Grasp,now);break;
      case FlipPhase::Grasp:advance(FlipPhase::Lift,now);break;
      case FlipPhase::Lift:advance(FlipPhase::Rotate,now);break;
      case FlipPhase::Rotate:advance(FlipPhase::Place,now);break;
      case FlipPhase::Place:advance(FlipPhase::Release,now);break;
      case FlipPhase::Release:advance(FlipPhase::Verify,now);break;
      default:return false;
    }
    return true;
  }
  bool observe(const RepairIdentity& id,double acquisition,double now,
               bool verified,bool matches_reference){
    tick(now);
    if(phase_!=FlipPhase::Verify||!matches(id)||!std::isfinite(acquisition)||
       acquisition<=phase_start_||acquisition<=last_observation_||
       acquisition>now||now-acquisition>.5)return false;
    if(last_observation_>phase_start_&&acquisition-last_observation_>.5)hits_=0;
    last_observation_=acquisition;
    if(!verified||!matches_reference){hits_=0;return false;}
    if(++hits_>=3){phase_=FlipPhase::Done;return true;}
    return false;
  }
  void tick(double now){
    if(running()&&(!std::isfinite(now)||now<phase_start_||now>=deadline_))
      fail("STAGE_TIMEOUT_OR_CLOCK_FAULT");
  }
  void cancel(){if(running())fail("CANCELLED_STOP_UNCONFIRMED");}
  bool running()const{return phase_!=FlipPhase::Idle&&phase_!=FlipPhase::Done&&phase_!=FlipPhase::Fault;}
  FlipPhase phase()const{return phase_;}
  uint32_t stageSequence()const{return stage_sequence_;}
  const std::string& reason()const{return reason_;}
private:
  bool matches(const RepairIdentity& id)const{
    return id.sequence==id_.sequence&&id.tower_id==id_.tower_id&&
      id.reference_version==id_.reference_version&&id.operation_id==id_.operation_id&&
      id.target_color==id_.target_color;
  }
  void advance(FlipPhase p,double now){
    phase_=p;++stage_sequence_;phase_start_=now;deadline_=now+timeout_;
    last_observation_=now;hits_=0;
  }
  void fail(const std::string& reason){phase_=FlipPhase::Fault;reason_=reason;}
  RepairIdentity id_;
  FlipPhase phase_=FlipPhase::Idle;
  uint32_t stage_sequence_=0;
  int hits_=0;
  double timeout_=0,angle_=0,phase_start_=0,deadline_=0,last_observation_=0;
  std::string reason_;
};
}
