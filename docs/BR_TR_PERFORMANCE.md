# BR/TR vision timing and reproducible capture

First execute model preflight on the correct target host, then start perception. In the same ROS domain, after sourcing the installed workspace:

```bash
python3 scripts/measure_vision.py br --seconds 30 --output br_metrics.json
python3 scripts/measure_vision.py tr --seconds 30 --output tr_metrics.json
```

Optionally pass --image-topic /br/camera/color/image_raw or /tr/camera/image_raw to measure received camera acquisition rate. This adds raw DDS traffic; use separate trials to estimate measurement overhead. The script creates subscribers only. Distinct frame/stamp keys avoid counting multiple detections as extra camera frames. Acquisition-to-observer age is NOT GPU execution time; it includes all processing, DDS and subscriber delay and needs a common ROS clock. Cuboid counts are per detection. No detections may produce no message. Empty streams are not a latency measurement. No true drop rate without input/output association. No actual hardware numbers are provided.

For an isolated repeatable BR capture after ensuring disk space, with your camera/TF topics active:

```bash
ros2 bag record -o br_vision_trial /br/camera/color/image_raw /br/camera/color/camera_info /br/camera/aligned_depth /br/vision/cuboid_keypoints /br/vision/cuboid_poses /br/vision/meic_logo_detection /br/vision/meic_logo_alignment /br/vision/mustika_pose /tf /tf_static /br/localization/health
```

Stop with Ctrl-C. Raw RGB-D recordings may be large. Replay only in a separate ROS domain with actual actuators, navigation and serial drivers disconnected. Do not replay recorded controller/mission commands. Choose whether to replay raw sensors or derived results; avoid duplicate producers for the same topics. Configure use_sim_time and --clock if reproducing acquisition-time checks; inspect bag timestamps/TF and camera calibration before judging results. No physical accuracy is inferred from playback.

Measure GPU/CPU process resources separately on the real host (nvidia-smi for BR, top/pidstat if installed). Record model SHA256, GPU/runtime, camera resolution and frame rate, active detectors, and model-check/vision JSON files with each trial.
