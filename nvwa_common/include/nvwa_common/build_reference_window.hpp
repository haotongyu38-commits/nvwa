#pragma once
#include <nvwa_common/tower_rules.hpp>
#include <cstdint>
#include <cmath>
#include <optional>
#include <string>
#include <vector>
namespace nvwa {
struct BuildTarget {
  uint64_t sequence=0;
  int site=0;
  std::string operation_id,rule_id,top;
  std::vector<std::string> layers;
};
struct BuildCompletion {
  uint64_t sequence=0;
  int site=0;
  std::string operation_id;
  double stamp=0;
  bool healthy=false,received=false,completed=false,physical_verified=false,stopped=false;
};
struct BuildObservation {
  int site=0;
  double stamp=0,confidence=0;
  std::string top;
  std::vector<std::string> layers;
  bool independently_verified=false,pose_valid=false;
  double first_evidence_stamp=0;
};
enum class BuildReferencePhase {Idle,WaitingCompletion,WaitingVision,Ready,Fault};
// No actuator commands or ROS publication. Callers must bind completion to a
// real, independently acknowledged task and commit a persistent version first.
class BuildReferenceWindow {
public:
  explicit BuildReferenceWindow(const TowerRulebook& rules):rules_(rules){}
  bool start(const BuildTarget& target,double ros_now,double steady_now,double timeout_s){
    if(phase_!=BuildReferencePhase::Idle||target.sequence<=last_sequence_||
       target.site<1||target.site>8||target.operation_id.empty()||target.rule_id.empty()||
       target.layers.empty()||target.layers.size()>3||target.layers.back()!="top200"||
       (target.top!="RED_UP"&&target.top!="BLUE_UP")||!std::isfinite(ros_now)||ros_now<=0||
       !std::isfinite(steady_now)||!std::isfinite(timeout_s)||timeout_s<=0||!std::isfinite(steady_now+timeout_s))return false;
    for(size_t i=0;i+1<target.layers.size();++i)
      if(target.layers[i]!="block350_red"&&target.layers[i]!="block350_blue")return false;
    TowerEvidence e{target.site,target.layers,target.top,1.,true,true,true};
    const auto match=rules_.classify(e);
    if(match.decision!=RuleDecision::MATCHED||match.rule_id!=target.rule_id)return false;
    target_=target;last_sequence_=target.sequence;started_=ros_now;
    last_ros_=ros_now;last_steady_=steady_now;deadline_=steady_now+timeout_s;
    completed_=last_observation_=0;hits_=0;ready_.reset();
    phase_=BuildReferencePhase::WaitingCompletion;return true;
  }
  bool completion(const BuildCompletion& f,double ros_now,double steady_now){
    if(!tick(ros_now,steady_now)||
       f.sequence!=target_.sequence||f.site!=target_.site||f.operation_id!=target_.operation_id||
       !fresh(f.stamp,ros_now)||f.stamp<=started_)return false;
    if(!f.healthy){fault();return false;}
    if(phase_!=BuildReferencePhase::WaitingCompletion)return false;
    if(!f.received||!f.completed||!f.physical_verified||!f.stopped)return false;
    completed_=f.stamp;phase_=BuildReferencePhase::WaitingVision;return true;
  }
  bool observe(const BuildObservation& o,double ros_now,double steady_now){
    if(!tick(ros_now,steady_now)||phase_!=BuildReferencePhase::WaitingVision||
       o.site!=target_.site||!fresh(o.stamp,ros_now)||o.stamp<=completed_||
       o.stamp<=last_observation_)return false;
    if(last_observation_>0&&o.stamp-last_observation_>.5)hits_=0;
    last_observation_=o.stamp;
    if(!std::isfinite(o.first_evidence_stamp)||o.first_evidence_stamp<=completed_||o.first_evidence_stamp>o.stamp||
       !o.independently_verified||!o.pose_valid||!std::isfinite(o.confidence)||
       o.confidence<.8||o.confidence>1||o.layers!=target_.layers||o.top!=target_.top){
      hits_=0;return false;
    }
    if(++hits_<3)return false;
    ready_=o;phase_=BuildReferencePhase::Ready;return true;
  }
  bool tick(double ros_now,double steady_now){
    if(!active())return false;
    if(!std::isfinite(ros_now)||!std::isfinite(steady_now)||ros_now<last_ros_||
       steady_now<last_steady_||steady_now>=deadline_){fault();return false;}
    last_ros_=ros_now;last_steady_=steady_now;return true;
  }
  void cancel(){if(active()||phase_==BuildReferencePhase::Ready)fault();}
  // Call after a successful durable reference write and publication.
  bool consume(){if(phase_!=BuildReferencePhase::Ready)return false;ready_.reset();phase_=BuildReferencePhase::Idle;return true;}
  BuildReferencePhase phase()const{return phase_;}
  const std::optional<BuildObservation>& ready()const{return ready_;}
  const BuildTarget& target()const{return target_;}
private:
  bool active()const{return phase_==BuildReferencePhase::WaitingCompletion||phase_==BuildReferencePhase::WaitingVision;}
  static bool fresh(double stamp,double now){return std::isfinite(stamp)&&stamp>0&&stamp<=now&&now-stamp<=.5;}
  void fault(){ready_.reset();hits_=0;phase_=BuildReferencePhase::Fault;}
  TowerRulebook rules_;BuildTarget target_;uint64_t last_sequence_=0;
  BuildReferencePhase phase_=BuildReferencePhase::Idle;
  double started_=0,completed_=0,last_observation_=0,last_ros_=0,last_steady_=0,deadline_=0;
  unsigned hits_=0;std::optional<BuildObservation> ready_;
};
}
