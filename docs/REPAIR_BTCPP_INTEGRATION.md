# BehaviorTree.CPP repair subtree in C++17

`nvwa_br_mission/src/repair_manager.cpp` implements a nonblocking repair task. On ROS2 Humble systems where CMake resolves BehaviorTree.CPP v4 (`behaviortree_cpp`, target `BT::behaviortree_cpp`), its 100ms timer ticks an actual `BT::Tree`: `AwaitControllerFeedback → VerifyRestoredTower`. Both are nonblocking state-checking BT actions; they do **not** drive a motor or publish success by themselves. Only the trusted C++ `RepairVerification` gate changes state after matching real ControllerFeedback and 3 consecutive post-command verified TowerState observations. Successful BT root tick emits the sequenced `MissionAck REPAIR_TOWER`, allowing EventDispatcher to request a fresh Nav2 route.

On systems missing BT.CPP v4, CMake intentionally builds the equivalent **nonblocking safety state machine** with no BT claim. This is a transparent degraded build, never a false motor-completion indicator. The template `trees/repair_tower.xml` matches the embedded tree; future team tasks may extend it with planning/collision/safety nodes only after real operation capabilities are defined.

No real `ReceiveData` struct from the user's original `TRT/include/types.h` was available; `nvwa_br_usart` currently decodes its documented provisional 20-byte Feedback. Confirm byte layout with STM32 firmware before enabling `enable_repair`.
