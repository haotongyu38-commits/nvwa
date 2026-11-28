# B53 current AprilTag integration (Isaac ROS CUDA)

Supersedes the detector choice in B53_TAG_REFERENCE.md. The earlier YOLO/Pupil
reference remains only for historical comparison; do not run it against this
archive. User supplied april_ws.zip, SHA256
092e41ceb84022acf54c971bcfcac567940d4aa516925e496515a44dc660d9e5.
Inspected source: april_ws/src/april_detector, package version 1.2.0,
Apache-2.0 package metadata. gpu_launch.py uses the existing component
nvidia::isaac_ros::apriltag::AprilTagNode with backends CUDA; detector_node.py
is a CSV/JSON bridge, not a YOLO detector. No .pt/.engine/.onnx files in archive.
No original file was changed or copied into NVWA.

The max_350 profile specifies 640x480 capture, 320x240 detector input, 350 fps,
tag36h11, configured size 0.12 m, tile_size 4, max_tags 8. These are configuration
values, not measured BR throughput, mounting geometry or accuracy.

## Opt-in launch (BR only)

Source ROS Humble and the actual working Isaac ROS environment. Check that the
component and interface are installed before launch:

```bash
ros2 pkg prefix isaac_ros_apriltag
ros2 interface show isaac_ros_apriltag_interfaces/msg/AprilTagDetectionArray
ros2 component types | grep -i apriltag
ros2 launch "$PWD/scripts/br_isaac_tag.launch.py" --show-args
```

Populate IMAGE_TOPIC, INFO_TOPIC, OPTICAL_FRAME, TAG_EDGE_M, TAG_ID, WIDTH and
HEIGHT from the actual camera pair, measured tag and fixed identity inventory.
Do not use the archive's unrelated USB camera calibration. First use the
existing BR image dimensions without resize; if later using resize/rectify,
route the exact matching CameraInfo from that processing stage and verify
native header preservation, encoding and corner coordinate space.

```bash
export ROS_DOMAIN_ID=21
ros2 launch "$PWD/scripts/br_isaac_tag.launch.py" \
  image_topic:="$IMAGE_TOPIC" camera_info_topic:="$INFO_TOPIC" \
  camera_id:=wrist tag_size_m:="$TAG_EDGE_M" tag_family:=tag36h11 \
  detections_topic:=/br/diagnostics/wrist/tag_native
```

Second terminal, same environment and domain:

```bash
python3 scripts/br_isaac_tag_observer.py \
  --camera wrist --frame "$OPTICAL_FRAME" --info "$INFO_TOPIC" \
  --detections /br/diagnostics/wrist/tag_native \
  --output /br/diagnostics/wrist/tag_observation \
  --family tag36h11 --ids "$TAG_ID" --width "$WIDTH" --height "$HEIGHT"
ros2 topic echo /br/diagnostics/wrist/tag_observation
```

No launch of original GStreamer camera, sender, CSV payload bridge or display
encoder. Native AprilTagDetectionArray retains detector output. Observer output
is diagnostic JSON, not authority. It requires exact capture-stamp CameraInfo,
configured resolution, optical frame and allowed fixed IDs; duplicate IDs,
missing tags, clipping, stale data and invalid calibration fail closed. Native
hamming/margin are not exposed in the inspected bridge, so diagnostic fields are
null; do not fabricate them. The observer does not publish pose; confirm native
corner winding/origin by physical rotations before using IPPE. Exact stamp
requirement may reject static/zero-stamped CameraInfo drivers; validate producer,
do not simply substitute latest CameraInfo. Clock reset requires restart.

## Geometry tests

```bash
python3 scripts/tag_pose_reference.py
python3 scripts/tag_led_projection.py
```

LED projection synthetic test passed in isolated OpenCV 4.13.0. Git blob
20fce525f510040c59c0bd84fd8e43c5190c7f26 verified against tested file.
Rejects clipping, negative depth, crossed/degenerate patch, nonrigid transform,
nonplanar patch. Patch coordinates must be measured in tag frame. Projection
does not establish visibility, front-facing emission, exposure, identity or OFF;
independent RGB/depth visibility checks still needed before C++ LedObserver.

## Acceptance status

- B53-00: previous a085426c fast/geometry CI success, Humble reported running.
- B53-01: current source/config audited; launch reuses the actual C++ detector,
  native observer implemented. ROS launch and camera/GPU test not executed.
  Isaac ROS availability/compatibility with BR environment not verified.
- B53-02: prior IPPE synthetic tests only; native convention, physical tag
  dimensions, TF, aligned depth and true accuracy remain unverified.
- B53-03: LED classifier previous geometry CI success; projection unit pass,
  combined real RGB-D visibility/ROS runtime still pending.
- B53-04 through B53-08 remain incomplete; no authority or actuation enabled.
