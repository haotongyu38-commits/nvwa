# Production TensorRT + YOLO11-Pose C++ contract

The C++ decoder nvwa_common/yolo_pose_decode.hpp accepts the *raw pre-NMS* Ultralytics YOLO11-Pose 3-class / 8-keypoint output with 31 channels:
[center_x, center_y, width, height, class_score_0, class_score_1, class_score_2, 8 * (keypoint_x, keypoint_y, keypoint_conf)].
The decoder handles both [31, N] and [N,31], per-class greedy NMS, and undoing the network letterbox transform. The engine adapter MUST inspect actual binding dimensions. If TensorRT engine already embeds NMS or changes tensor ordering, use a separate decoder and fail validation rather than silently misparse.
Net input resolution is defined by validated engine manifest, not hardwired to 640/960. Model class IDs are block350_red, block350_blue, top200.
Backends to implement using NVIDIA TensorRT 10 C++ API: engine deserialize, create execution context, bind input/output tensor shapes, allocate reusable CUDA buffers, async H2D/inference/D2H, synchronization, FP16 format checks, detector node ROS image input, error handling, clock and health publishing. Do NOT claim TensorRT engine is operational yet.
Distortion-calibrated CameraInfo and aligned Depth are separate from this decoder. 8 corner indices must match R8 bottom-center convention and confidence mask.
