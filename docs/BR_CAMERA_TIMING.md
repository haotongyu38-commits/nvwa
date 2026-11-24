# Camera hub timing correction

Each source keeps its own bounded eight-entry depth acquisition history and monotonically increasing RGB/info. The selected fresh RGB frame can wait at most 40 ms in steady time for matched depth, even if newer RGB images keep arriving. Matching remains exact optical frame, image dimensions and at most 20 ms acquisition skew. If no match arrives, publish RGB-only rather than attach unrelated depth. A lower-priority source with complete data may proceed while a higher-priority source waits. Each camera acquisition is forwarded at most once. The hub remains one-output-per-tick, prioritized or pinned source selection, not a guarantee of simultaneous dual-camera fusion. Independent camera pipelines are required for that. No hardware measurement claimed. New standard-library regression tests wait expiry, matched depth, RGB-only input, reset and rollback.

## B-F01: fair hub dispatch (first increment)

When no `preferred_camera_id` is configured, the sorted camera list is now traversed from a cursor advanced after each successful publication. A perpetually ready camera cannot starve another ready camera; invalid or depth-waiting streams are skipped, and a recovered stream can rejoin. The RGB subscription keeps only the newest pending sample (depth cache and thresholds are unchanged). `preferred_camera_id` remains an explicit hard pin: no implicit failover to an uncalibrated task view. If that pin is lost, the hub stays fail-closed. The Hub change is complemented by the per-camera latest-only TensorRT worker and independent inference/pose statistics described below; these are software counters, not hardware performance measurements. Standalone scheduler tests cover simulated continuous dual input, unequal rates, latest-only eligibility, loss/recovery and the existing depth wait budget. ROS topic ordering, real driver timestamps and end-to-end fairness still require integration tests. No safety threshold or message definition changed.

 
## B-F01 — shared TensorRT inference scheduling

The BR TensorRT Pose subscription only copies each image into a bounded
latest-only slot keyed by optical `frame_id`; a dedicated single worker owns
the shared TensorRT engine and consumes ready camera slots in round-robin order.
A newer pending image replaces the older pending image for that same camera.
The executor remains free to receive the other camera while GPU inference runs.
The queue rejects duplicate/older acquisition stamps and is bounded to 16 camera
identities. This provides fair scheduling when cameras are ready, not simultaneous
inference and not a guarantee against upstream camera-driver drops.

`/br/diagnostics/cuboid_inference_stats` reports per-camera input frames,
superseded frames, stale rejections, inference attempts, keypoint detections,
input FPS and inference FPS. `/br/diagnostics/cuboid_pose_frame_status` reports
per-camera completed valid-pose frames and effective observation FPS. Effective
observation FPS counts acquisition frames that complete with at least one valid
pose; it is not the detector FPS. All rates are measured over steady-time
windows. These are software counters, not real-hardware performance results.
