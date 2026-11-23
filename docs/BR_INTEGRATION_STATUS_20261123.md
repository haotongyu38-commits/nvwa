# BR C++ integration checkpoint — 2026-11-23
## Source files
- nvwa_br_tensorrt: TensorRT 10 engine C++ input RGB and output YOLO Pose (GPU build opt-in).
- nvwa_br_pose_fusion: /br/vision/cuboid_keypoints -> /br/vision/cuboid_poses and quality, depth geometric improvement attempted.
- nvwa_br_top_face: joins aligned per-object keypoints, RGB and pose, checks true top-face visibility, outputs relative red-blue direction.
- nvwa_br_world: tf2 timestamped camera->map, measured 8 sites, block tracks and top-direction temporal consensus, publishes **unverified candidates**.
- nvwa_br_monitor: accepts only authoritative VERIFIED completed/re-observed tower states, maintains static/dynamic TF and confirmed opponent change events.
- nvwa_br_mission: dispatches confirmed events, requires separate Nav2 cancellation and physical safe hold ACK before repair.
- br_nav2_owner: true Nav2 NavigateToPose GoalHandle, sends ACK only after CANCELED action result, reissues stored GEOMETRIC goal for new route. Default DISABLED.
## Launch
- vision: ros2 launch nvwa_br_pose_fusion br_vision_pipeline.launch.xml engine_path:=/absolute/engine
- with verified field geometry and a live map transform: add enable_world:=true field_yaml:=/absolute/official_field.yaml
- mission supervision (disabled motion): ros2 launch nvwa_br_mission br_mission_control.launch.xml
## Why the whole robot is not yet automatic
NO physical chassis safe-hold protocol / motor driver implemented here, no validated camera SDK and model binding on BR GPU, no 34-tower official taxonomy, no authoritative state verifier, no manipulator behavior tree/ROS Action. The event dispatcher deliberately stops on missing ACK rather than pretending success; the world candidate is NEVER automatically forwarded as verified observation. ROS2 Humble CI validates only CPU compilation/tests (TensorRT executable skipped).
## Integration cautions
All Nav2 action clients on BR must be consolidated under br_nav2_owner: a second client invalidates cancellation ownership. Nav2 action result CANCELED is not the same as hardware safe-stop ACK. Never connect simulated ACK producers to live controllers. A field pose loss must freeze autonomous motion via electrical safety interface; not implemented here yet.
