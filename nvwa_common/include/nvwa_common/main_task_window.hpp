#pragma once
#include <nvwa_common/mission_rank.hpp>
#include <cstdint>
#include <set>
#include <limits>
namespace nvwa {
enum class MainTaskPhase {Idle,Running,Done,Interrupted,Fault};
struct MainTaskFeedback {
  uint64_t sequence=0,world_revision=0;
  std::string identity,task;
  int target_id=-1;
  double stamp=0,first_evidence_stamp=0;
  bool healthy=false,completed=false,hardware_confirmed=false,vision_confirmed=false;
  bool stopped=false,empty_tool_confirmed=false;
  double action_completion_stamp=0;
};
inline bool supportedMissionTask(const std::string& task){
  return task=="BUILD_TOWER"||task=="REPAIR_TOWER"||task=="TRANSFER"||task=="COLLECT_MUSTIKA";
}
// Shadow contract only. No actuator commands and no inferred completion.
// An interruption latches until a separate supervisor confirms recovery.
class MainTaskWindow {
public:
  bool select(const std::vector<MissionCandidate>& items,uint64_t revision,double ros,double steady,
      double remaining,double reserve,bool localization_valid,bool safe_to_start){
    if(phase_!=MainTaskPhase::Idle||!revision||revision<last_revision_||
       !std::isfinite(ros)||ros<=0||!std::isfinite(steady))return false;
    std::vector<MissionCandidate> eligible;
    std::set<std::string> identities;
    for(const auto& c:items){
      if(c.identity.empty()||!identities.insert(c.identity).second)return false;
      if(!supportedMissionTask(c.task)||completed_.count(c.identity))continue;
      if((c.task=="BUILD_TOWER"||c.task=="REPAIR_TOWER")&&(c.target_id<1||c.target_id>8))continue;
      eligible.push_back(c);
    }
    auto chosen=rankMission(eligible,remaining,reserve,localization_valid,safe_to_start);
    if(!chosen||sequence_==std::numeric_limits<uint64_t>::max()||completed_.size()>=4096)return false;
    active_=*chosen;revision_=last_revision_=revision;++sequence_;
    started_=last_ros_=ros;last_steady_=steady;last_feedback_=ros;
    deadline_=steady+remaining-reserve;
    if(!std::isfinite(deadline_)){fail("INVALID_DEADLINE");return false;}
    phase_=MainTaskPhase::Running;reason_.clear();return true;
  }
  bool tick(double ros,double steady,bool healthy){
    if(phase_!=MainTaskPhase::Running)return false;
    if(!healthy){fail("HEALTH_LOST_STOP_UNCONFIRMED");return false;}
    if(!std::isfinite(ros)||!std::isfinite(steady)||ros<last_ros_||
       steady<last_steady_||steady>=deadline_){fail("DEADLINE_OR_CLOCK_FAULT");return false;}
    last_ros_=ros;last_steady_=steady;return true;
  }
  bool feedback(const MainTaskFeedback& f,double ros,double steady){
    if(!tick(ros,steady,true)||!active_||f.sequence!=sequence_||
       f.world_revision!=revision_||f.identity!=active_->candidate.identity||
       f.task!=active_->candidate.task||f.target_id!=active_->candidate.target_id||
       !std::isfinite(f.stamp)||f.stamp<=last_feedback_||f.stamp>ros||ros-f.stamp>.5)return false;
    last_feedback_=f.stamp;
    if(!f.healthy){fail("TASK_ADAPTER_FAULT");return false;}
    if(!f.completed)return false;
    // Terminal evidence must be entirely after physical completion.
    if(!f.hardware_confirmed||!f.vision_confirmed||!f.stopped||!f.empty_tool_confirmed||
       !std::isfinite(f.action_completion_stamp)||f.action_completion_stamp<=started_||
       !std::isfinite(f.first_evidence_stamp)||f.first_evidence_stamp<=f.action_completion_stamp||
       f.first_evidence_stamp>f.stamp){fail("INCOMPLETE_TERMINAL_EVIDENCE");return false;}
    completed_.insert(active_->candidate.identity);last_completion_receipt_=ros;phase_=MainTaskPhase::Done;
    reason_="TASK_TERMINAL_EVIDENCE_CONFIRMED";return true;
  }
  void interrupt(){if(phase_==MainTaskPhase::Running){phase_=MainTaskPhase::Interrupted;reason_="INTERRUPTED_STOP_UNCONFIRMED";}}
  // A plan acquired before confirmed completion cannot start the next task,
  // even if DDS delivers it after the behavior tree returns to Idle.
  bool acceptsBatchStamp(double stamp)const{
    return std::isfinite(stamp)&&stamp>0&&stamp>last_completion_receipt_;
  }
  double lastCompletionReceipt()const{return last_completion_receipt_;}
  bool consume(){if(phase_!=MainTaskPhase::Done)return false;active_.reset();phase_=MainTaskPhase::Idle;return true;}
  MainTaskPhase phase()const{return phase_;}
  uint64_t sequence()const{return sequence_;}
  uint64_t revision()const{return revision_;}
  const std::optional<MissionRank>& active()const{return active_;}
  const std::string& reason()const{return reason_;}
private:
  void fail(const char* reason){phase_=MainTaskPhase::Fault;reason_=reason;}
  MainTaskPhase phase_=MainTaskPhase::Idle;std::optional<MissionRank> active_;
  std::set<std::string> completed_;
  uint64_t sequence_=0,revision_=0,last_revision_=0;
  double started_=0,last_ros_=0,last_steady_=0,last_feedback_=0,deadline_=0,last_completion_receipt_=0;
  std::string reason_;
};
// Store only advisory repair intent, never an executable candidate/recipe.
// A subsequent fresh planning batch must establish current eligibility again.
class DeferredRepairWindow {
public:
  bool observe(const std::optional<MissionRank>& ranked,uint64_t revision,double stamp,
               const MainTaskWindow& current){
    if(current.phase()!=MainTaskPhase::Running||!current.active()||
       current.active()->candidate.task=="REPAIR_TOWER"||!revision||
       revision<current.revision()||!std::isfinite(stamp)||stamp<=last_seen_)return false;
    last_seen_=stamp;
    if(!ranked||ranked->candidate.task!="REPAIR_TOWER"||
       ranked->candidate.identity.empty()||ranked->candidate.target_id<1||
       ranked->candidate.target_id>8){intent_.reset();return false;}
    intent_=ranked->candidate.identity;return true;
  }
  const std::optional<std::string>& intent()const{return intent_;}
  bool requiresFreshPlan(const MainTaskWindow& current)const{
    return bool(intent_)&&current.phase()==MainTaskPhase::Done;
  }
  void clear(){intent_.reset();}
private:
  std::optional<std::string> intent_;
  double last_seen_=0;
};
}
