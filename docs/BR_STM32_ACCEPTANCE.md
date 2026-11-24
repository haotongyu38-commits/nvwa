# STM32 / BR integration acceptance checklist

This is a ROS contract and hardware acceptance checklist, NOT a new wire format. Existing V1 layout and operation codes remain unchanged.

| Interface | Current BR status | Firmware/adapter acceptance |
|---|---|---|
| STOP_HOLD | Command + matching feedback; monotonic deadline | Actual chassis and actuator stopped, not just command received |
| REPAIR_TOWER | V1 operation 2, single pending command | Identity/session protection; actual operation completion and stopped feedback |
| Release hold | No agreed V1 release confirmation | Define explicit request, actual release ACK, safe control owner, timeout and failure behavior; no automatic release |
| Logo alignment | LogoAlignment on ROS, original image dx/dy pixels | Agree frame/sign, pixel units, validity, observation age and task binding; close loop on STM32; not a 3D Logo pose |
| Build / transfer | Diagnostic MaterialStageFeedback and committed TowerState | Agreed real stage identity, possession sensor, actual completion, stopped state, task-bound feedback |
| Mustika | Diagnostic stage feedback and placement evidence | Real grasp/release confirmation, possession monitoring and destination binding |
| Odometry-only | Pose telemetry, velocity disabled by default | Agree pose frame, validity and units; no velocity in this mode |
| Relocalized navigation | Existing optional velocity field | Only valid active navigation command, expiry, exclusive ownership and verified release |
| Link reset | Host clears pending buffers and latches on failure | Firmware watchdog, session/sequence replay protection, no re-execution of old operation, safe reconnect |

No software diagnostic DONE is permission to actuate. V1 cannot prove an echoed operation ID/site or a fresh firmware session; do not claim full replay protection. A host-side fault/velocity invalidation is not evidence of physical stop. Before testing motors, agree MCU watchdog, hold/release handshake, E-stop, ownership, operation identity and measured feedback. Do not map diagnostic topics into production command topics.

## Acceptance sequence

1. CPU build, pure algorithm regression, isolated ROS main BT integration.
2. Hardware disconnected: verify configured topic names, types, TF, acquisition time, invalid/expired states.
3. Controller bench: verify fresh/wrong sequence, timeout, duplicates, link interruption, actual stop, release, and safe reset. Record wire captures; do not infer physical movement from packet transmission.
4. Single task with restrained robot and real hardware feedback, then independent post-action perception.
5. Combined tasks only after previous stages pass. Record measured latency and accuracy, not nominal thresholds.

Automated script scripts/test_main_mission_integration.py verifies the synthetic diagnostic transfer and Mustika paths, rejects wrong stage/target and old evidence, and checks completed-identity exclusion and localization fault latch. It runs only the three shadow executables on unique remapped topics and localhost DDS. It does not test actual firmware, Nav2, GPU inference, full tower-building reference generation, or physical execution.
