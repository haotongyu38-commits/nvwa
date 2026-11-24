# NVWA implementation status — 2026-11-23
## Hardware ownership
TR: separate RC manual mini PC, optional monocular assistance. MEIC LOGO pose is exclusively computed by BR.
BR: its own mini PC, both RGB-D cameras (Azure Kinect + D455), MID360, field localization, C++ vision and autonomous mission software.
All production source is C++17 / rclcpp / ament_cmake / XML launch. Archived R8 Python experiments are reference only.

## Implemented in source
- nvwa_br_tensorrt: TensorRT 10 C++ runtime load/infer, image letterbox RGB CHW and 31-channel 3-class/8-keypoint output decoding, NMS, publishing CuboidKeypoints with frame-scoped detection index. GPU executable opt-in only.
- nvwa_br_pose_fusion: C++ ROS2 PnP + aligned RGB-D plane/edge/corner attempts, robust 2D+3D SE3 refinement, per-detection CuboidPose output and quality flags.
- nvwa_br_world: refuses missing eight-site official prior, uses historical map<-camera TF to generate 3D site-associated short-term block tracks and partial TowerState candidates with verified=false.
- nvwa_common/top_face.hpp: top face perspective warp/HSV red-blue canonical direction with synthetic unit tests; not yet connected to real camera/world top orientation.
- nvwa_br_monitor: completed immutable reference TF, observed dynamic TF and change event after repeated verified observations.
- nvwa_br_mission: sequenced directive/ACK C++ event dispatcher for CANCEL_CURRENT_NAV, CONFIRM_SAFE_HOLD, REPAIR_TOWER and RESUME_REPLAN, NOT a real Nav2/actuator Action adapter.
- nvwa_br_meic_logo: BR-side OpenCV IPPE MEIC LOGO PnP.
- nvwa_field_tools: official geometry template -> Nav2 2D occupancy PGM (no invented dimensions).
- nvwa_common: pure geometry, RANSAC, global corner association, pose fusion, RGB-D ROI, ball sphere fitting, tower state, field localization and route graph.

## Validation
C++ ROS2 Humble CI was successful for commits bf3d22ac, a6a2925c, 76f0ee57 and 00d817c6, covering earlier foundations. Latest commits are still running or queued on GitHub Actions and must not be claimed as passed.
TensorRT 10 GPU executable is disabled in CI because the runner lacks CUDA and TensorRT. Actual RTX BR hardware, engine input/output bindings, USB camera depth alignment, model accuracy and runtime latency are NOT verified.
No real Nav2 cancel acknowledgement, chassis safe-hold acknowledgement, repair action or BehaviorTree.CPP task tree is connected. No physical motion bridge enabled. Official V3 field geometry and authoritative 34-structure taxonomy are missing, so no confirmed 8-tower repair trigger can be executed from raw pose.
Current world output is partial candidate, verified=false. Do NOT automatically publish it to /br/tower/observed or let it interrupt gameplay.
