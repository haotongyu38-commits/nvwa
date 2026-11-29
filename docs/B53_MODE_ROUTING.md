# B53-08 model routing and production backend requirements

BR: all five YOLO models use C++ TensorRT 10 / CUDA, without CPU or OpenVINO fallback. TR: existing Intel OpenVINO only. Original AprilTag Isaac CUDA project is frozen; no change to it. CPU-only builds are host/ROS tests of non-inference components, not deployment.

The optional br_vision_mode_router is a local image dispatcher, not a detector or a task selector. It defaults to IDLE until explicitly configured. ALL sends both cameras to all five model paths, while the other profiles select task-relevant models. All profiles use the same TensorRT executables. The router does not load engines, free VRAM, guarantee downstream synchronization, revoke in-flight evidence, or automatically enable a C task mode.

Production build: scripts/build.sh br. This enables TensorRT and verifies all five executable paths exist. TR build unchanged. For a standalone router test use explicit measured head/wrist topics and optical frames. For GPU runtime, connect each model's configured image_topic (Pose image_topics) to the corresponding /br/vision_input/{head,wrist}/{pose,seg,led,logo,mustika} topic. Start only one pipeline, not parallel raw and routed subscriptions. ALL is for concurrency verification and can overload the GPU; tune the per-camera dispatch rate from actual measurements. No model weights or class names are invented.

ros2 run nvwa_br_tensorrt br_vision_mode_router --ros-args -p head_image_topic:="$HEAD_RGB" -p head_optical_frame:="$HEAD_FRAME" -p wrist_image_topic:="$WRIST_RGB" -p wrist_optical_frame:="$WRIST_FRAME" -p mode:=ALL

ros2 topic echo /br/diagnostics/vision_mode_router

Runtime model manifests and TensorRT GPU checks remain required. Current isolated environment cannot validate ROS/CUDA execution. No changes to TR source or control interfaces.
