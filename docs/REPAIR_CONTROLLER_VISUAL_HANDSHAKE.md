# BR repair operation chain (C++17)

```text
Tower VERIFIED change -> EventDispatcher
 -> Nav2-owned goal CANCEL ACK
 -> chassis STOP_HOLD command via unique MEIC UART
 -> real ReceiveData: actuator_stopped + command_received + healthy
 -> HoldBridge CONFIRM_SAFE_HOLD ACK
 -> REPAIR_TOWER directive
 -> BRRepairManager requires verified immutable /br/tower/finished_reference
 -> /br/controller/command REPAIR_TOWER with same sequence
 -> UART MEIC SendData; STM32 receives
 -> UART received frame maps to ControllerFeedback
 -> require command_received, operation_completed, physical_result_verified
 -> 3 distinct fresh post-feedback /br/tower/observed matching original
 -> MissionAck success (same sequence), then dispatcher RESUME_REPLAN
```

`br_repair_manager` is a **nonblocking ROS2 supervisory node** for the repair task, not a robot arm driver. It is fail-closed by default: `enable_repair:=false`. To enable, supply real verified completed tower reference and a physical controller protocol. It never emits success from a sleep or dummy timer. Only reads actual ControllerFeedback and TowerState. A health error or timeout publishes NACK and dispatcher faults.

The original usart.zip was missing `TRT/include/types.h`. Therefore its exact ReceiveData layout has NOT been checked. The current USART adapter receives its locally defined `nvwa::serial::Feedback` and publishes `/br/controller/feedback`. It is a **provisional** mapping, not a guarantee of byte-for-byte compatibility with the STM32 firmware. User must confirm actual ReceiveData fields before hardware activation.

**Remaining BT.CPP stage**: wrap this nonblocking supervisor as a custom BehaviorTree.CPP action node and attach to mission tree; the serial/visual safety contract is now implemented independently so a BT tick/halt cannot bypass it. No claim of completed mechanical repair while no firmware is connected.
