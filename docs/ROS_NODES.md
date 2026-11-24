# C++17 ROS 2 Humble runtime
```bash
source /opt/ros/humble/setup.bash
cd /data/workspace/nvwa
colcon list
colcon build
colcon test --packages-select nvwa_common
colcon test-result --verbose
source install/setup.bash
ros2 launch nvwa_br_monitor tower_monitor.launch.xml
ros2 launch nvwa_br_meic_logo br_meic_logo.launch.xml logo_width_m:=0.2 logo_height_m:=0.1
ros2 launch nvwa_br_pose_fusion br_pose_fusion.launch.xml
```
The logo dimensions in the example are **illustrative only**. Supply calibrated MEIC marker dimensions.
BR tower state sources: /br/tower/finished_reference (verified operation) and /br/tower/observed (trusted detector); events /br/tower/events; reference TF immutable, observed TF dynamic.
BR MEIC LOGO inputs: /br/camera/camera_info and /br/vision/meic_logo_corners, output /br/vision/meic_logo_pose; production camera remap required.
BR cuboid inputs: /br/vision/cuboid_keypoints, /br/camera/color/camera_info, /br/camera/aligned_depth; output /br/vision/cuboid_pose and /br/vision/cuboid_pose_quality.
No TensorRT producer for these inputs has been integrated yet. Real ROS2 hardware runtime build is not verified.
