#pragma once
// 任务检查点与中断状态机（BR 事件抢占的核心状态机）。
//
// 来源：远端协作者 nvwa_common/interrupt.hpp，按工作书拆包后归入
// nvwa_event_manager；**符号改名**是为了避免与已有的 EventInterruptManager
// （事件队列/优先级/去抖，另一个模块）混淆：
//   MissionCheckpointManager -> MissionCheckpointManager
//
// 语义（必须守住）：取消 ≠ 安全停止。只有适配器在"取消成功 + 底盘驻停确认"
// 双 ACK 之后才能调用 cancellationAndStopAcknowledged 进入 REPAIR。
// 恢复时只回到任务检查点，绝不恢复旧速度/路径。
#include <cstdint>
#include <deque>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
namespace nvwa::mission {
struct Checkpoint {
  std::string task;
  int target_id=-1;
  uint64_t world_version=0;
};
enum class MissionPhase {IDLE,RUNNING,CANCEL_PENDING,REPAIR,FAULT};
struct InterruptEvent {std::string id;int tower_id;};
class MissionCheckpointManager {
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
    active_=Checkpoint{"repair_tower",e.tower_id,0};
    phase_=MissionPhase::REPAIR;
  }
  void repairVerified(uint64_t new_version) {
    if(phase_!=MissionPhase::REPAIR)throw std::logic_error("not repairing");
    if(!queue_.empty()){
      auto e=queue_.front();queue_.pop_front();
      active_=Checkpoint{"repair_tower",e.tower_id,new_version};
      return;
    }
    active_=saved_;
    if(active_)active_->world_version=new_version;
    saved_.reset();
    phase_=active_?MissionPhase::RUNNING:MissionPhase::IDLE;
    // Planner must create a NEW path from actual pose.
  }
  void repairFailed() {
    if(phase_!=MissionPhase::REPAIR)throw std::logic_error("not repairing");
    active_.reset();phase_=MissionPhase::FAULT;
  }
  MissionPhase phase() const {return phase_;}
  const std::optional<Checkpoint>& active() const {return active_;}
 private:
  MissionPhase phase_=MissionPhase::IDLE;
  std::optional<Checkpoint> active_,saved_;
  std::deque<InterruptEvent> queue_;
  std::set<std::string> seen_;
};
} // namespace nvwa::mission
