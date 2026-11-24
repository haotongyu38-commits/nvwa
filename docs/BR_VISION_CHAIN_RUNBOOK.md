# BR C++ TensorRT → CuboidKeypoints → RGB-D pose → tower candidates
Inputs must originate from the same BR camera:
- /br/camera/color/image_raw (RGB8 / BGR8)
- /br/camera/color/camera_info (matching optical frame)
- /br/camera/aligned_depth (synchronized, metric and aligned)
- TensorRT 10 static float32 bindings [1,3,H,W] to [1,31,N] or [1,N,31], 3 classes and 8 labeled keypoints.
- Optionally field map: eight actual tower site coordinates and map<-camera tf2.

Build on BR GPU:
```bash
source /opt/ros/humble/setup.bash
cd /data/workspace/nvwa
colcon build --cmake-args -DNVWA_BUILD_TENSORRT=ON
source install/setup.bash
ros2 launch nvwa_br_pose_fusion br_vision_pipeline.launch.xml \
  engine_path:=/absolute/path/to/tower_pose.engine \
  image_topic:=/br/camera/color/image_raw \
  camera_info_topic:=/br/camera/color/camera_info \
  aligned_depth_topic:=/br/camera/aligned_depth
```
Optional field_yaml:=/absolute/path/to/field.yaml only after verifying eight official site positions and map TF.
Check topics:
```bash
ros2 topic hz /br/vision/cuboid_keypoints
ros2 topic echo /br/vision/cuboid_poses --once
ros2 topic echo /br/vision/cuboid_pose_quality
ros2 topic echo /br/world/tower_candidates --once
```
If engine binding layout is different, fail and re-export rather than reinterpret silently. The current camera, actual TensorRT engine, visual positioning and full Nav2 mission have NOT been hardware validated. This is source-level integration, no motor command enablement.
