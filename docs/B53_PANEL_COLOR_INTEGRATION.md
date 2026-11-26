# B53 display panel — revised operator requirement

2026-11-26: the original april_ws.zip is frozen. SHA256
092e41ceb84022acf54c971bcfcac567940d4aa516925e496515a44dc660d9e5.
Do not replace its detector, configuration, camera driver or model. The
earlier B53_ISAAC_TAG_INTEGRATION.md launch is historical, not the recommended
runtime. Use the operator's already working original process.

A changing screen tag is an observed label, not permanent identity. The
LED model directly predicts visible color classes. No ID/color-to-task or
motion mapping is implemented. The V6 taskbook defines a provisional inventory-
only label (red count, blue count, top count) with total capacity <=3; it carries
no target tower, task opcode, action or mission priority. The official Q&A
supports treating visible QR/light changes as environmental observations, but
does not separately spell out this structured inventory code. Written organizer
clarification remains pending before any C-line behavior relies on it. Until
then, it is diagnostic/advisory only. C must independently review legality and
determine tasks with physical evidence. No TR DDS bridge or CSV payload forwarding.

See docs/V6_VISUAL_COORDINATION_TASK.md for the three-layer protocol, ID map,
consensus gates, ROS boundary and hardware acceptance plan.

## Software regression

```bash
g++ -std=c++17 -Wall -Wextra -Werror -UNDEBUG -Invwa_common/include \
  nvwa_common/test/test_yolo_led_decode.cpp -o /tmp/nvwa_led_test
/tmp/nvwa_led_test
python3 scripts/panel_observation.py
```

Both ran successfully in the isolated environment; exact Git blobs verified:
decoder 4aaee8da2e329001016f127551467bded930dfb2,
test 3f1453e0e722c26d36b0872b0e66e4b7d9566226,
panel e166a43d196a8c022ebcc394b15b653df6a08e6c.
Fast core and CTest registration added. ROS/CUDA runtime not tested here.

## Model requirements

Use a separately trained YOLO11 Detect engine, static batch 1, FP32 bindings,
raw 4+C class probability output, no integrated NMS or objectness.
Class count 2–16 and actual ordered class names must match the training dataset.
FP16 internal compute is supported by the existing runtime if exported with
FP32 bindings. Inspect engine shape and compare with Python output on same images.
Train one box enclosing the whole visible LED ring, not individual diodes;
vary tag IDs independently from LED colors. OFF requires a validated dataset
and visibility evidence; no detection never means OFF.

Build only in a sourced BR workspace with the existing TensorRT/CUDA dependencies:
```bash
colcon build --packages-select nvwa_br_tensorrt --cmake-args -DNVWA_BUILD_TENSORRT=ON
source install/setup.bash
```

Model self-check, with actual engine and actual ordered string-array YAML:
```bash
ros2 run nvwa_br_tensorrt br_tensorrt_led --ros-args \
  -p engine_path:="$LED_ENGINE" -p class_names:="$LED_CLASSES" -p check_model_only:=true
```

## Isolated diagnostic integration

Run original AprilTag normally; do not run additional detector launch. Observe
its native /tag_detections and the *same detector input image stage*.
For the archive default fast_gst profile, resizing occurs before publishing
/image_raw, so that topic and /camera_info may already be 320x240. Other profiles
may use /image_resized or /image_rect. Inspect actual topics, exact timestamps,
encoding, sizes and frame; matching names/sizes alone do not prove pixel alignment.
Use an isolated BR domain, never a TR runtime topic or DDS bridge.

Set IMG, INFO, FRAME, WIDTH, HEIGHT, IDS from the actual running camera and
allowed visual label inventory; IDS is a shell array. No defaults for target IDs.
Use one LED inference stream, initially at an independently measured suitable
rate; the node's ROS queue is depth one and checks age before/after inference.
Do not run a heavy GPU test while the operator trains R9.

```bash
python3 scripts/br_isaac_tag_observer.py --camera panel --frame "$FRAME" \
  --info "$INFO" --detections /tag_detections \
  --output /br/diagnostics/panel_tag --family tag36h11 \
  --ids "${IDS[@]}" --width "$WIDTH" --height "$HEIGHT"
ros2 run nvwa_br_tensorrt br_tensorrt_led --ros-args \
  -p engine_path:="$LED_ENGINE" -p class_names:="$LED_CLASSES" \
  -p image_topic:="$IMG" -p optical_frame:="$FRAME" \
  -p output_topic:=/br/diagnostics/panel_led
python3 scripts/br_panel_diagnostic.py --tag /br/diagnostics/panel_tag \
  --led /br/diagnostics/panel_led --output /br/diagnostics/panel_observation \
  --verified-same-pixel-grid
```

Run commands in separate sourced terminals. Last flag requires actual same-pixel
verification; do not use for cross-camera pairing. Same acquisition only,
single tag and single enclosing LED bbox, stale/ambiguous/conflicting inputs
rejected. Output is diagnostic JSON; valid means only a stable pixel-label candidate
(default 3 distinct pairs across at least 100 ms, maximum gap 180 ms,
TTL 300 ms). ID/color/source changes, negative frames, replays and expiry reset
evidence. It never verifies physical inventory, screen freshness, identity or OFF.
The raw dynamic tag is not restricted to the proposed inventory dictionary.
No physical identity, measured pose, material or grasp verification implied.
Native detector and LED producer must use acquisition stamps. Consumer must
check TTL independently; producer watchdog may be delayed during GPU inference.
Clock reversal requires restarting diagnostic nodes.

## Open gates

B53-01 external reader implemented, actual ROS smoke test pending. B53-02
reference IPPE remains offline and is no longer a required identity mechanism.
B53-03 decoder UNIT_PASS; actual weights, GPU engine validation and measured
color accuracy still missing. B53-04 diagnostic pairing core UNIT_PASS,
ROS integration untested; multi-frame stable confirmation and C typed contract
pending. B53-05/06/07/08 not closed; actual Seg engine, physical Mustika model,
ROS rendered regression and real sensor data remain needed. No hardware or
field acceptance is claimed.
