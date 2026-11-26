# B53-05 — Seg runtime and pixel association (diagnostic)

No edits to the operator's april_ws.zip, R9 data/weights, main, or other agent
branches. This change preserves the existing Pose runtime. It does not publish
authoritative CuboidPose or change clearance/placement gates.

## CPU regression evidence

```bash
g++ -std=c++17 -Wall -Wextra -Werror -UNDEBUG -Invwa_common/include \
  nvwa_common/test/test_pose_seg.cpp -o /tmp/test_pose_seg
/tmp/test_pose_seg
g++ -std=c++17 -g -fsanitize=address,undefined -UNDEBUG -Invwa_common/include \
  nvwa_common/test/test_pose_seg.cpp -o /tmp/test_pose_seg_san
/tmp/test_pose_seg_san
```

Both commands actually passed in isolated Linux. The exact final source blobs:
- yolo_pose_decode.hpp b57ecf46a65c15ba5e3148ab336949747fd64406
- yolo_seg_decode.hpp dd8e7f9af6624bd3534975a861479f9600033bdc
- pose_seg_association.hpp a41472a71d924c7a1355ed153816829faf6e0b4e
- test_pose_seg.cpp 1a67f7a36add1c3b3944626a91abb769acffb44c

CPU tests cover two raw layouts, coefficients/prototypes, letterbox, crop, empty
mask, malformed/truncated tensors, NMS, class mapping, one-to-one matching,
camera/grid/stamp mismatches, depth erosion and missing depth. Synthetic only.
Fast core and CTest registered; full CI for this HEAD not yet observed.

## Required real model manifest

Record actual weight/ONNX/engine paths and SHA256, training run, ordered class
names, model task, input size, batch, dtype, mask coefficient count, detection
and prototype names/shapes, export versions and flags, device, CUDA/TRT version.
No actual R9 model was available here; do not infer channel counts from a filename.
The initial C++ runtime accepts exactly three named linear FP32 device bindings:
static batch-one input [1,3,H,W], raw detections [1,4+C+M,N] or [1,N,4+C+M],
and NCHW prototypes [1,M,PH,PW]. No embedded NMS, objectness, dynamic shape,
quantized bindings or guessed tensor names. Use FP16 internal compute only if
bindings meet the contract. A different export requires an explicit adapter.

R9 tower-combination masks and single block masks are distinct semantic units.
Do not assign 34 tower classes to Pose class IDs by number. Only an actual
single-block segmentation class can map to red350/blue350/top200. Non-block
classes map to -1 and remain separate evidence. The mapping is an explicit
argument to the CPU association function, not a hard-coded production mapping.

## Isolated GPU check (not run in this environment)

```bash
colcon build --packages-select nvwa_common nvwa_br_tensorrt \
  --cmake-args -DNVWA_BUILD_TENSORRT=ON
source install/setup.bash
ros2 run nvwa_br_tensorrt br_tensorrt_seg --ros-args \
  -p engine_path:="$SEG_ENGINE" -p class_names:="$SEG_CLASSES" \
  -p input_tensor:="$SEG_INPUT" -p detection_tensor:="$SEG_DETECTION" \
  -p prototype_tensor:="$SEG_PROTOTYPE" -p mask_coefficients:="$SEG_MASKS" \
  -p check_model_only:=true
```

All variables must be set from the actual engine/manifest. SEG_CLASSES is an
ordered YAML string array. Smoke test validates two finite raw outputs, not mask
accuracy. For image diagnostics set check_model_only false, explicit local BR
image_topic, optical_frame, pixel_grid and output_topic. Run separate instances
with unique ROS node names and topics for each camera; no additional camera
drivers. One latest-only subscription (depth 1); timeout before/after inference.
DiagnosticArray contains complete frame count, class/box data and bounded
row-major foreground start:length runs in original grid. No authoritative
consumer is connected. Independently validate source freshness and calibration.

## Remaining integration

CPU mask decode uses bilinear prototype logits sampled in original pixel grid
and box crop, not a claim of numerical equivalence to Ultralytics. Compare same
recorded images against Python masks/boxes/classes, including asymmetric
letterbox, boundary cases, same-color adjacent blocks and cropped objects.
Conservative conflict or clipping can reject the entire frame: measure recall
and tune with real data, not by silently relaxing safety gates.

Same-camera, exact acquisition stamp, dimensions and verified pixel-grid ID
are required for Pose/Seg and mask-depth matching. The 1-pixel eroded mask
filters boundary/background and invalid/out-of-range depth; geometric outlier
rejection, unmasked occlusion checks, real multi-plane support and existing
symmetry/color-axis validation must still be integrated. Do not replace
unmasked occlusion evidence with selected mask pixels. No hidden-face guesses.
Do not report joint 3-D success for a Pose-only fallback.

GPU node compilation, engine binding check, runtime numerical parity, live
Pose/Seg/RGB-D consumer, actual field accuracy, dual-camera scheduling and
latency measurement remain open. ROS and TensorRT were unavailable in the
isolated environment. B53-07 existing ROS rendered Mustika regression also
cannot run without ROS; no new claim of Mustika acceptance.
