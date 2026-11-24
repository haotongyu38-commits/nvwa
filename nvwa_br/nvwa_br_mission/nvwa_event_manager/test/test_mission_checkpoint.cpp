// 任务检查点恢复：只恢复检查点，不恢复速度/路径（类型层面没有这些字段）。
#include <nvwa_event_manager/mission_checkpoint.hpp>
#include <cassert>
#include <iostream>
int main() {
  nvwa::mission::MissionCheckpointManager mission;
  mission.start({"build", 6, 1});
  mission.pushEvent({"e1", 2});
  mission.pushEvent({"e2", 3});
  assert(mission.phase() == nvwa::mission::MissionPhase::CANCEL_PENDING);
  mission.cancellationAndStopAcknowledged();
  assert(mission.active()->target_id == 2);
  mission.repairVerified(4);
  assert(mission.active()->target_id == 3);
  mission.repairVerified(5);
  assert(mission.active()->target_id == 6 && mission.active()->world_version == 5);
  std::cout << "mission checkpoint tests passed\n";
  return 0;
}
