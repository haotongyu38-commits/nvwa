# V6 Visual Coordination — TR/BR read-only visual state protocol

Status date: 2026-11-26
Branch: B53-chatgpt-vision
Owner: BR vision integration (C-line consumes advisory observations only)

## 1. Decision and rule boundary

The official ROBOCON 2027 Q&A entry "TR 的灯光/被动标识是否属于向 BR 通信，BR 视觉识别的允许边界"
was asked by 五邑大学主赛 on 2026-11-14 and answered by 陆际联 on
2026-11-15 10:29. The answer says TR light on/off/color can be treated as
environmental changes sensed by BR; the follow-up about QR codes was affirmed
as an understandable interpretation, and the answer states that TR cannot
direct BR. Source: https://qa.robocon.org.cn/

This supports passive observation of visible TR state. It is NOT a blanket
approval for task commands, target tower selection, action sequencing,
mission priority, remote control, or a bidirectional protocol. Any expansion
beyond visible state/inventory labels requires a separate written organizer
answer. No command or acknowledgement channel is in scope.

**Authority invariant:** TR display/lighting is an advisory environmental
observation only. BR/C independently chooses tasks from its own eight-tower
world model, local physical evidence, rule checks and mission planner.
Visual inventory never marks a physical item as present, acquired, held,
transferred or verified. BR must independently confirm material identity and
gripper/placement evidence before changing physical inventory or acting.

## 2. Three independent visual layers

Operator priority (2026-11-26): keep the supplied AprilTag project unchanged;
the screen's dynamic tag is an observed target/label ID, not a robot identity.
The generic raw tag + YOLO ring-color diagnostic remains available independently
of the proposed inventory dictionary. Do not require a fixed tag or four-zone
hardware for the initial single-ring detector. Fixed tags/Logo are optional
geometric references, and the inventory dictionary is a provisional experiment,
not a replacement for the operator's target-label use case. Task semantics
remain unassigned until the organizer and C-line review.

YOLO11 Detect is the primary LED color detector. Train the initial single-ring
model with one bounding box around the visible ring, independent of the displayed
tag ID. HSV is an optional offline baseline, not a requirement or substitute for
the trained model. Four-zone hardware and per-zone YOLO boxes are an optional
extension; do not use a whole-ring class to claim four independent zones.

### Layer A — optional fixed geometry reference

- One or more large, matte, rigidly mounted fixed AprilTags identify the TR
  reference and support relative pose.
- Fixed identity IDs are explicit configuration from a reserved field map;
  never assume an unused ID or use a dynamic inventory ID as identity.
- The MEIC Logo remains an independent pixel-level fine-alignment cue.
- Pose is not enabled until native corner order/handedness, actual tag size,
  camera calibration, image processing stage, tag-to-TR-base extrinsic and
  acquisition-time TF are measured and rotation-tested.
- Formula, once calibrated:
  T_base_camera * T_camera_fixed_tag * inverse(T_TR_base_fixed_tag).
- A tag pose candidate is not contact, grasp, transfer or collision evidence.

### Layer B — dynamic inventory label

One large AprilTag image at a time on the serial display. STM32 may switch
pre-generated images; it does not need to generate AprilTag bitmaps. This is
a visible inventory label only, not a task/target command.

Protocol v1, family tag36h11:

    ID = 100 + 16*R + 4*B + T

R, B and T are the displayed counts of red base/middle, blue base/middle and
top pieces respectively. Each is in [0,3] and R+B+T must be <=3, matching
the TR three-piece carrying limit for these items. ID 100 means 0/0/0;
ID 121 means 1/1/1. IDs in 100..163 whose decoded total exceeds 3 are
reserved-invalid and MUST be rejected. Values are counts claimed by the
display, not object identities and not proof of physical stock.

A fresh camera timestamp only proves that a new image was captured; it does
not prove that the serial display updated. A frozen screen can continue showing
a perfectly decodable old tag. Protocol v1 has no freshness heartbeat, so
display_freshness_verified is always false. A stable label may be used only as
a weak supply hint; it must not commit a mission, mutate physical inventory or
replace observation of the actual items at transfer. Do not call the label
"fresh inventory" until an independently measured and rule-approved liveness
mechanism exists.

Only this inventory tuple is encoded. No target tower index, desired tower
color, task opcode, action, mission priority, remote stop/start, acknowledgement
or handshake field. The BR may use a stable claim to anticipate a possible
supply, but it must visually/physically verify each actual item at transfer.

The 36h11 family is already used by the existing AprilTag pipeline; confirm
the actual configured family and tag bitmap generation tool before printing.
Keep the display tag large (one code occupies most of the screen), with quiet
zone, matte/non-glare cover, stable brightness and no animation while being
read. Never use the dynamic tag as the sole geometric reference.

### Layer C — YOLO single-ring primary; optional four-zone RGB status panel

For the optional four-zone hardware only, use physically separated, baffled,
diffused zones; no high-rate flashing:

| Zone | Meaning | Stable indication |
|---|---|---|
| ZR | red base/middle presence | red = reported present; dark = reported absent only when visibility/exposure are verified |
| ZB | blue base/middle presence | blue = reported present; dark = reported absent only when visibility/exposure are verified |
| ZT | top-piece presence | white = reported present; dark = reported absent only when visibility/exposure are verified |
| ZS | mechanism state | green = ready; yellow = moving/busy; magenta = fault; dark = unknown |

The three material zones indicate presence only, not quantity. Exact counts come
from the dynamic inventory label. OFF/dark is never inferred from no detection:
the corresponding ROI must be visible, unoccluded, in-frame and exposure-valid.
A camera/ROI/exposure failure yields UNKNOWN, not absent or ready.

Keep light away from the material-viewing camera path where possible; use
separate zones, hoods and a diffuser to reduce bloom and red/blue spill onto
physical blocks. Initial deployment uses static illumination, not PWM signaling.

## 3. ROS boundary

Initial implemented input/output:

- Input /br/diagnostics/tr_inventory_tag: existing BR AprilTag observer JSON
  (diagnostic_only=true, exact capture stamp, camera/frame, family and corners).
- Output /br/vision/tr_inventory: typed nvwa_interfaces/TrInventory,
  explicitly marked advisory and physical_inventory_verified=false.

Planned after independent acceptance:

- /br/vision/tr_observed_state: four-zone stable LED states and panel health.
- /br/vision/tr_relative_pose: fixed-tag pose candidate with covariance and
  acquisition-time transform evidence.
- /br/diagnostics/tr_observation_health: source age, rejected-frame reason,
  tag/LED visibility and calibration health.

No TR-side ROS/DDS bridge, CSV command forwarding, controller topic, MissionGoal,
MissionDirective, MissionAck or actuator permission is added. Existing
AprilTag source archive remains frozen at SHA256
092e41ceb84022acf54c971bcfcac567940d4aa516925e496515a44dc660d9e5.

## 4. Inventory observation gates

- One configured camera, optical frame, tag family and diagnostic input.
- Exact capture stamp, monotonic time, configured camera/frame and TTL.
- One unique inventory tag per frame; duplicate or multiple inventory tags
  invalidate the sample.
- Require convex, in-image corners and a minimum measured pixel footprint.
- Native observer currently reports hamming and decision_margin as null; do not
  invent them. Record this as a producer limitation and evaluate real detection
  quality from recorded frames.
- Require >=3 consecutive same-ID frames spanning >=100 ms (defaults); reset
  consensus on missing, conflicting, malformed, stale, duplicate or replayed data.
- Expire after 300 ms by default. Time reversal fails closed; restart after a
  ROS clock epoch reset.
- Do not convert a tag decode directly into MissionInventoryItem or verified
  physical world state.

## 5. Hardware and perception acceptance

1. Measure TR display/tag dimensions and fixed-tag-to-base transform.
2. Measure BR camera intrinsics, distortion, actual image stage/resolution,
   exposure, frame rate and TF. Do not infer these from camera model names.
3. At planned transfer and pre-positioning distances, record >=30 independent
   samples per distance, tag rotations 0/90/180/270, oblique views, glare,
   motion blur, partial occlusion, blank display and stale-frame cases.
4. Measure tag detection rate, ID confusion matrix, latency, stale rejection,
   corner reprojection and pose error against a physical reference.
5. For each LED zone, test red/blue/white/green/yellow/magenta/dark under actual
   arena lighting, exposure changes, reflections, material-color spill and
   partial occlusion. OFF/UNKNOWN must be separately tested.
6. Verify display updates are atomic from the camera's perspective. Prefer
   a stable hold interval after each inventory update; no rapid cycling.
7. Test fixed AprilTag and Logo independently; then measure their agreement.
8. Validate no GPU contention with existing YOLO11 Pose/Seg and navigation.

No real-world distance, accuracy, screen size or LED range is accepted until
these measurements exist.

## 6. Work breakdown

- VC-01: protocol/rule boundary and taskbook — DONE.
- VC-02: inventory ID encode/decode, capacity validation and temporal consensus — HOST UNIT PASS; CI confirmed.
- VC-03: typed ROS inventory observer node and diagnostic health — IMPLEMENTED; ROS/Humble package build and runtime smoke test pending.
- VC-04: YOLO single-ring raw color + dynamic tag same-frame consensus — CPU reference tested; ROS integration pending. Optional four-zone geometry and HSV baseline remain experimental; per-zone YOLO binding, independent exposure/visibility and hardware measurements remain TODO.
- VC-05: fixed-tag relative pose with native corner convention and measured
  tag-to-base extrinsic — BLOCKED on calibration/physical rotation tests.
- VC-06: MEIC Logo fine alignment fusion, independent of inventory — TODO.
- VC-07: C-line advisory integration; must not mutate physical inventory or
  issue tasks from TR observations — TODO.
- VC-08: organizer clarification for dynamic inventory codes and any proposed
  richer interaction — PENDING; do not implement commands while pending.
- VC-09: hardware/arena acceptance and fault injection — TODO.

## 7. First implementation acceptance

The inventory decoder must pass:
- all 20 count tuples with R+B+T<=3 round-trip through IDs;
- reject out-of-range IDs and all reserved tuples with total >3;
- ID 100 -> 0/0/0 and ID 121 -> 1/1/1;
- reject wrong family, wrong camera/frame, bad/duplicate/multiple tag records,
  malformed/nonconvex/out-of-image quads, stale and replayed timestamps;
- no valid state before the temporal consensus gate;
- reset after a missing frame, code change or excessive inter-frame gap;
- TTL expiry transitions to UNKNOWN;
- no output path to mission/actuator interfaces.

## 8. Current limitations

This is an advisory state-observation feature, not robot-to-robot control.
Current BR AprilTag observer consumes native AprilTag detections and publishes
diagnostic JSON; it does not expose native hamming/margin. Existing LED
classifier is a YOLO color-candidate detector, with optional four-zone
geometry/HSV baseline not required for the initial single-ring deployment. Existing LedObserver provides a CPU temporal color classifier but
does not yet have four-zone ROS acquisition wiring. Existing IPPE geometry is
synthetic-only and native corner convention is unverified. No TR hardware,
screen, light bar or actual camera test is claimed.
