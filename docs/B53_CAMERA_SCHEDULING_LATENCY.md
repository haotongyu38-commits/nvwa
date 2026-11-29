# B53-06/08 — camera ingress, temporal evidence and latency

## Changes
- Pose: optional equal-length image_topics / optical_frames string arrays,
  unique local BR topics and frame names; one sensor-data depth-one subscription
  per camera and one existing round-robin latest-only GPU worker. Old image_topic
  mode remains available for compatibility; it cannot guarantee upstream
  multiplexed delivery fairness.
- Reject future/stale/invalid inputs before queue insertion, and reject expired
  Pose results after preprocess/inference/decode, before publishing keypoints.
  Existing frame heartbeat receives RESULT_EXPIRED with zero candidates.
- Logo/Mustika: per-source monotonic replay check, pre/post inference age
  guards, optional optical_frame and output_topic for isolated instances.
  Existing topic defaults are retained. Consumers must independently expire
  observations during camera disconnect. No new actuation or TF authority.
- Frame tracker: sticky invalid state after conflicting counts or extra
  detections; trim even invalid insertions; cross-camera eviction ordered by
  acquisition stamp instead of alphabetical camera name. This does not provide
  a reserved quota per camera; evaluate under high-rate asymmetric capture.
- Pose per-camera bounded 128-sample windows expose process p50/p95/p99/max
  and capture-to-host-publication p50/p95/p99. Process includes preprocessing,
  GPU synchronization and decode (not pure GPU kernel time). Capture metric
  ends at host publish-call completion, excluding DDS transport and downstream
  fusion; for empty frames the measurement precedes the status publication.
  No timing claim until real data is collected.

## Test evidence
Local C++17 -Wall -Wextra -Werror runs passed for:
- test_inference_latency.cpp: rolling window, invalid timing, quantiles including
  p99, per-camera independent samples. Exact final blobs:
  e133dddaa2c80c55729e67248c6d408e6de95038 and
  df032f6d9f32b9e56d9be03fce3cdff844aefed9.
- test_vision_frame_faults.cpp: sticky contradiction, 100 malformed-frame
  bounded cache and chronological cross-camera eviction. Exact blobs:
  a2e90e1b0a22e35b524541863eeee5bd2e4eecbf and
  711171f7381ca73e74d4322f6bbaff45b77e0593.

Both are registered in fast core and CTest. ROS/TensorRT is unavailable in
the isolated environment; new nodes are not compiled here. GitHub Actions
previous HEAD 4f121429 returned failure with zero job steps and unavailable
logs; cause is not established. Do not claim full CI pass.

## Diagnostic run
Use measured topic/frame names, actual engine and existing BR-only domain:
```bash
ros2 run nvwa_br_tensorrt br_tensorrt_pose --ros-args \
  -p engine_path:="$POSE_ENGINE" \
  -p image_topics:="$BR_RGB_TOPICS" -p optical_frames:="$BR_OPTICAL_FRAMES"
ros2 topic echo /br/diagnostics/cuboid_inference_stats
```
BR_RGB_TOPICS and BR_OPTICAL_FRAMES are ordered YAML string arrays. Do not
assume device frame IDs; confirm from actual publishers. The existing fusion
node still needs correct synchronized CameraInfo/aligned depth routing. This
command starts only Pose, not the entire vision pipeline.

## Remaining
Model selection by task mode, cross-model GPU resource profiling, source
disconnect and epoch-reset integration, actual per-camera capture-to-consumer
latency, calibration/TF and Logo dx/dy validation, eight-tower evidence tests,
R9/LED model manifests and live accuracy remain open. Test single-model then
selected concurrent models; do not launch all models during user training.
Original AprilTag archive SHA256 unchanged:
092e41ceb84022acf54c971bcfcac567940d4aa516925e496515a44dc660d9e5.
