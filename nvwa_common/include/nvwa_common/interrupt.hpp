#pragma once
#include <cstdint>
#include <deque>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
namespace nvwa {
struct Checkpoint {
  std::string task;
  int target_id=-1;
  uint64_t world_version=0;
};
enum class MissionPhase {IDLE,RUNNING,CANCEL_PENDING,REPAIR,FAULT};
struct InterruptEvent {std::string id;int tower_id;};
class InterruptManager {
 public:
  void start(const Checkpoint& c) {
    if(phase_!=MissionPhase::IDLE) throw std::logic_error("mission already running");
    active_=c;phase_=MissionPhase::RUNNING;
  }
  bool pushEvent(const InterruptEvent& e) {
    if(!seen_.insert(e.id).second)return false;
    queue_.push_back(e);
    if(phase_==MissionPhase::RUNNING)phase_=MissionPhase::CANCEL_PENDING;
    return true;
  }
  // Invoked by adapter ONLY after successful action cancellation AND safe-stop ACK.
  void cancellationAndStopAcknowledged() {
    if(phase_!=MissionPhase::CANCEL_PENDING || queue_.empty())
      throw std::logic_error("missing safe cancellation");
    if(!saved_)saved_=active_;
    InterruptEvent e=queue_.front();queue_.pop_front();
    active_event_=e;
    active_=Checkpoint{"repair_tower",e.tower_id,0};
    phase_=MissionPhase::REPAIR;
  }
  void repairVerified(uint64_t new_version) {
    if(phase_!=MissionPhase::REPAIR)throw std::logic_error("not repairing");
    if(!queue_.empty()){
      auto e=queue_.front();queue_.pop_front();
      active_event_=e;
      active_=Checkpoint{"repair_tower",e.tower_id,new_version};
      return;
    }
    active_event_.reset();
    active_=saved_;
    if(active_)active_->world_version=new_version;
    saved_.reset();
    phase_=active_?MissionPhase::RUNNING:MissionPhase::IDLE;
    // Planner must create a NEW path from actual pose.
  }
  void repairFailed() {
    if(phase_!=MissionPhase::REPAIR)throw std::logic_error("not repairing");
    active_event_.reset();active_.reset();phase_=MissionPhase::FAULT;
  }
  const std::optional<InterruptEvent>& activeEvent()const{return active_event_;}
  MissionPhase phase() const {return phase_;}
  const std::optional<Checkpoint>& active() const {return active_;}
 private:
  MissionPhase phase_=MissionPhase::IDLE;
  std::optional<Checkpoint> active_,saved_;
  std::optional<InterruptEvent> active_event_;
  std::deque<InterruptEvent> queue_;
  std::set<std::string> seen_;
};
} // namespace nvwa
