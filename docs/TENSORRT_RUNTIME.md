# BR TensorRT 10 C++ runtime (hardware opt-in)
Package: nvwa_br_tensorrt. ROS2 Humble / rclcpp / OpenCV / CUDA Runtime / TensorRT 10 C++ APIs.
Build on the BR NVIDIA PC:
```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to nvwa_br_tensorrt --cmake-args -DNVWA_BUILD_TENSORRT=ON
source install/setup.bash
ros2 launch nvwa_br_tensorrt br_tensorrt_pose.launch.xml engine_path:=/absolute/path/to/tower_pose.engine
```
Input /br/camera/color/image_raw (RGB8/BGR8), output /br/vision/cuboid_keypoints (CuboidKeypoints). Existing BR pose fusion consumes that topic with CameraInfo and aligned Depth.

Only **static NCHW float32 [1,3,H,W] input** and **raw float32 [1,31,N] or [1,N,31] output** are accepted. TensorRT FP16 internal compute is fine if bindings remain float32. Engine with dynamic shapes, embedded NMS, FP16 I/O, different channel ordering, different 3 classes / 8 point definitions is REJECTED rather than silently decoded. Validate engine shape/precision/profile, CUDA + TensorRT 10 build compatibility and keypoint order on the actual BR computer.
RGB letterbox uses fill=114 and bilinear resize; CHW float [0,1] in RGB order. Original ROS header and camera frame preserved. Confidence threshold and per-class NMS applied. No inference benchmarking or camera hardware validation has been performed. Camera optical frame must be correct for downstream PnP.
CI deliberately builds this package with NVWA_BUILD_TENSORRT=OFF because public Ubuntu runner lacks the GPU SDK. **A green CI does not validate this GPU executable**.
