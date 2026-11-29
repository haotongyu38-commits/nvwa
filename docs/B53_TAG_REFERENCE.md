# B53 AprilTag reference integration — non-authoritative

The original detector source and model remain outside this repository and are
not modified. The reference wrapper imports the existing OBB/pose/classical
inference methods without calling the original V4L2 constructor. It subscribes
to one existing BR image stream; run separate instances with separate node names
and diagnostic topics if testing multiple cameras. No TR DDS or motion output.

## Offline geometry regression

```bash
python3 scripts/tag_pose_reference.py
```

The synthetic regression passed in the isolated development environment using
OpenCV 4.13.0. The tested file's Git blob is
0845f2a14514a6d190f1f2e0c353ecbd64421c31.
This is not evidence for the native decoder corner convention, camera calibration,
ROS execution, GPU performance or real positioning accuracy.

## Reference ROS smoke test

Use the actual original source, actual config and actual model path; do not
re-export or retrain solely for this smoke test. Source ROS Humble and the
appropriate environment containing cv_bridge, pupil_apriltags and, for YOLO,
the already working Ultralytics/TensorRT dependencies.

```bash
python3 scripts/br_tag_reference.py --help
# Set TAG_SOURCE, TAG_CONFIG, TAG_MODEL, TAG_FAMILY, IMAGE_TOPIC,
# CAMERA_ID and OPTICAL_FRAME to the actual measured/configured values.
export ROS_DOMAIN_ID=21
python3 scripts/br_tag_reference.py \
  --source "$TAG_SOURCE" --config "$TAG_CONFIG" \
  --engine yolo_obb --model "$TAG_MODEL" --family "$TAG_FAMILY" \
  --image "$IMAGE_TOPIC" --camera "$CAMERA_ID" --frame "$OPTICAL_FRAME"
```

In a second sourced terminal: `ros2 topic echo /br/diagnostics/tag_reference`.
The wrapper preserves native decode corners and hamming; rejects unexpected
family, unknown quality, cropped/degenerate quads and duplicate accepted IDs.
It uses capture stamps, latest-frame replacement, one worker and TTL. Default
hamming limit is zero; margin and TTL are diagnostic parameters, not field
acceptance thresholds. Clock reversal fails closed; restart reference node
before a replay with an earlier clock epoch. No new authoritative typed topic.

For classical comparison, change --engine to classical and omit --model. Use
the same recorded frames, compare IDs and ordered corner pixels with the original
project (rotations 0/90/180/270, partial occlusion, negative samples, multiple
tags). Do not connect the diagnostic JSON to the task controller.

## Open gates

- B53-01: source methods reused; ROS and model smoke test not run here. Need actual
  config, weights, native decoder versions and licensing. Native C++ runtime
  migration/typed interface still pending.
- B53-02: reference IPPE geometry and aligned depth rejection exercised with
  synthetic inputs. Verify decoder corner order, measured tag edge, mount
  transform, acquisition-time TF, aligned depth and distortion convention.
  No measured BR/TR pose or physical accuracy claim.
- B53-03: CPU classifier core exists; physical ROI projection, independent
  visibility/exposure validation and ROS integration still pending.
- B53-04 onward: no new authoritative scene observation or actuator permission.
  All unknown or expired evidence must remain unknown.
