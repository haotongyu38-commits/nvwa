# C++ fused pose optimization (initial algorithm implemented)
File: nvwa_common/include/nvwa_common/pose_fusion.hpp
Inputs: initial candidate PnP camera<-object SE3, measured RGB/Depth calibration, CAD vertex coordinates, YOLO 2D corners, independently measured depth 3D corners. Computes robust Gauss-Newton optimization with 6DOF left Lie update and joint 2D+3D residual Jacobians. Rejects underconstrained information matrices, behind-camera points, large residual and unreasonable conditioning. Uses robust Huber-like weights and trust-step clipping.
The optimizer does **not** solve the critical 2D/3D correspondence or initialize pose: run R8 PnP with symmetric candidate selection first, extract actual planes/edges/corners, then establish model corner associations and feed evidence. Do not pretend inferred points are actual depth observations. Configure weights from measured calibration covariance; synthetic weights are only for tests.
TODO: add model face plane and 3D line residuals, true Levenberg-Marquardt acceptance/rejection, calibrated covariance and noise models, corner matching Hungarian/adjacency, RGB-D API adapter and true field data. Do not claim real-world precision from synthetic test.

 
## B-F06 — frame-complete invalidation contract

The BR TensorRT Pose detector publishes one `diagnostic_msgs/DiagnosticArray` on
`/br/diagnostics/cuboid_frame_status` for every processed RGB acquisition.
The array header is the original camera acquisition header (not inference time).
The status is named `br_tensorrt_pose/frame`, with `hardware_id=header.frame_id`.
Messages are `DETECTIONS_READY`, `NO_DETECTIONS`, or `INFERENCE_ERROR`.
Values include per-camera `frame_sequence`, `detection_count`, and
`inference_completed_ns`. The keypoint messages keep the same acquisition
header and declare the frame's post-NMS detection count.

Pose Fusion correlates detector heartbeats and keypoints by exact
`(frame_id, acquisition_stamp)`. It emits
`/br/diagnostics/cuboid_pose_frame_status` only after every expected detection
has been processed, or emits a bounded-time failure. A no-detection, inference
failure, invalid calibration/depth frame, all-rejected frame, camera switch,
or camera stream timeout also emits a tombstone on `/br/vision/cuboid_poses`:
`pose_valid=false`, `class_id=255`, `frame_detection_count=0`, and
`quality=<reason>`. Per-detection failures use the original class and
`detection_index` with `pose_valid=false`. Invalid tombstones never contain
a usable pose. The legacy `/br/vision/cuboid_pose` PoseWithCovarianceStamped
topic cannot represent validity and must not be used as an authoritative
current-state interface.

Consumer contract for C line: subscribe to the rich `CuboidPose` stream and
the pose-frame diagnostic stream. Treat a frame as an atomic camera snapshot:
buffer results by (frame_id, acquisition_stamp), apply them only after
`POSE_FRAME_COMPLETE` or `POSE_FRAME_COMPLETE_WITH_REJECTIONS`, and replace
that camera's previous detection set rather than retaining detections absent
from the new frame. On any tombstone / invalid frame event, immediately revoke
all affected state for that camera; never refresh a pose using message receive
time. Header stamp remains acquisition time even for timeout tombstones; the
diagnostic `event_time_ns` records when revocation was emitted. Reject
out-of-order acquisition stamps. Camera liveness is tracked independently per
optical frame: interleaved CameraHub frames from another camera do not revoke
this camera's observations. Only that camera's stream timeout, calibration or
explicit invalidation revokes its state. Task-level camera pinning remains a
CameraHub/C-line responsibility. Localization-health / map-TF invalidation
remains owned by A/C because this node publishes camera-frame geometry only.

No STM32 protocol or shared message definition was changed. The new diagnostic
topics are additive. This contract still requires C consumer adoption and ROS
DDS integration validation before end-to-end safety can be claimed.
