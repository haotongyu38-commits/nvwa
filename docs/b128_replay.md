# B128 fixed RGB-D replay benchmark (v1)

Purpose: stop changing camera position and scene for every geometry revision.
This first implementation re-runs the actual installed R9 Detect, Seg,
ROI and geometry pipeline, one recorded acquisition at a time. No camera
is launched during replay. No C++ perception or existing build scripts
are changed. It is a developer regression harness, not a motion launcher.

## Record once

Stop the live camera and BR pipeline first. Use ROS Humble and the existing
RealSense driver overlay. From the dedicated worktree:

```bash
bash scripts/b128_replay.sh record benchmark_v1 --fps 10 --seconds 180
```

Or omit --seconds, stop with Ctrl+C. 10 FPS is the default to reduce disk
use. Use --fps 30 for dense acquisition cadence (minimum 30ms retained
interval, jitter can skip frames). Record known near/far distances, adjacent
towers, moving camera, and empty background; preserve a distance/scene
annotation separately for accuracy evaluation. No need to circle towers.
Recorder uses a new isolated localhost DDS domain (88 by default), launches
only the D455 driver, pairs raw RGB/registered depth/CameraInfo by original
header frame and 12ms configured acquisition window. It keeps original
CDR messages, compressed losslessly in SQLite, not video. Reports received,
evicted, cadence and unpaired counts; only synchronized triples are inputs.
No silent resampling of depth or calibration. Dataset is finalized only
on normal duration completion or user Ctrl+C after recording valid frames.
A failed/incomplete directory remains .partial; never reused automatically.
Storage varies with image content; allow several GB for 3min/10FPS.

Default storage ~/nvwa_replay/datasets/benchmark_v1/{frames.sqlite3,
camera.yaml,manifest.json,camera.log}. Set B128_REPLAY_ROOT before both
record/replay to put large data on another disk, e.g. /data/nvwa_replay.
Keep the dataset immutable. No model files or datasets are committed.

## Re-run any revision

```bash
bash scripts/b128_replay.sh build
B128_METRIC_RECT=preview B128_ZOOM=off bash scripts/b128_replay.sh replay benchmark_v1 --label V4
# After applying and building the next algorithm:
B128_METRIC_RECT=preview B128_ZOOM=off bash scripts/b128_replay.sh replay benchmark_v1 --label V5
bash scripts/b128_replay.sh compare benchmark_v1 V4 V5
```

Receipt validates installed binaries and clean tracked source. Uses recorded
config (paths relative to the worktree), hashes all three engine files and
records git revision, config and dataset hashes, relevant experiment flags.
Override B128_METRIC_RECT=off/shadow/preview or B128_ZOOM for experiments.
No ROS camera driver, controller, actuator or auxiliary inference launch in
replay. ROS_LOCALHOST_ONLY=1, domain 88 (set B128_REPLAY_DOMAIN to an unused
domain, never the live one). Existing nodes in the isolated graph cause
failure. Stop any live GPU workload to avoid timing budget interference.

Each step publishes /clock at the recorded latest acquisition stamp, then
original CameraInfo, depth, and RGB CDR. Clock is held while processing.
Wait for b54/trace/geometry with exactly the input RGB timestamp, then
verify the original depth and info timestamp offsets and acquisition
calibration. Missing/invalid ACK stops the run, not silently dropping
inputs. Existing geometry wall-time budgets stay enabled. Replayed
timestamps preserve inter-acquisition gaps, but simulated age does not
measure real acquisition latency. Publication timing is serial, not
equivalent to 30Hz live GPU contention. SensorDataQoS/clock behavior
needs actual Humble integration validation.

Run output ~/nvwa_replay/runs/benchmark_v1/V4/{run.json,pipeline.log,
geometry.jsonl.gz,summary.json}. Incomplete runs cannot be compared.
Compare checks dataset hashes and exact frame IDs/stamps, flags model
changes, and reports non-inferred CAD and inferred preview separately by
distance, reason histogram, wall timing, and full-metric display frames.
These are counts/diagnostics, not labeled detection accuracy.
Same inputs do not guarantee identical inference/timing due to wall budgets
and scheduling. Repeat identical revision if needed to quantify variance.

## Explicit limitations / next phase

* Optical-local RGB-D only: no IMU/TF/odom capture or replay in v1;
  use only with the current level-camera experiment (world-coordinate
  tracking and actual gravity are not evaluated).
* Full network inference re-runs on each frame. Raw inference caching,
  geometry-only injection, synchronized comparison video and annotated
  ground-truth evaluation are separate follow-up work, not implemented.
* No physical hardware or ROS2 runtime verification performed by the
  remote author. First record a short dataset (10–15 sec) and confirm
  replay complete before collecting the full benchmark. The fixture must
  be real RGB-D; old diagnostic logs cannot recreate the raw input.
* Do not use simulation playback for movement, verified tower claims,
  or real-time frame-age acceptance. Do not change live bringup scripts.

Dependency-free unit fixtures: `/usr/bin/python3 scripts/test_b128_replay.py`.
The report streams frame diagnostics rather than retaining all full trace
rows in memory. The effective B53/B54/B56/B121/B123/B128 environment is
recorded for comparison. No test execution is claimed here.

## Recording preview (desktop)
Recording now opens a live RGB / aligned-depth side-by-side window by default.
It displays the latest saved synchronized acquisition (not an unrelated live
frame), saved frame count, elapsed time, target FPS, central depth estimate,
RGB-depth stamp difference, unpaired/evicted counters, and a stale-pair warning.
Press Q, Esc, close the window, or Ctrl+C to finalize. Zero-frame recordings
are not valid. The display uses system Python OpenCV/NumPy; no inference is
launched, and preview pixels never replace the original lossless messages.
For SSH or no display, explicitly pass --headless. Center depth is a local
median of an 11x11 patch, not a measured tower distance. This window is not
an algorithm overlay and no MP4 is produced. Runtime GUI not tested remotely.

## Clock handshake and stalled-frame diagnostics
Before each RGB submission the controller repeatedly publishes the exact
recorded /clock tick until the existing pipeline wall-timer stats header
confirms the same tick. This prevents racing startup or ROS clock delivery.
The clock stays fixed for geometry processing. This deliberately adds up
to roughly one second of wall wait per frame (stats timer period), not
included in step_wall_ms. This is correctness-first offline replay, not
real-time throughput. No freshness gate, geometry budget or data changed.
last_checkpoint.json saves the current phase, expected/observed clock,
latest task/trace stamps, trace row counts and pipeline counters. Failed
runs remain incomplete: use a fresh --label to retry. Runtime verification
requires the user's ROS environment; the prior frame-0 timeout alone
cannot establish its cause.

## Large-message delivery fix
The V4_retry checkpoint showed correct simulation time, calibration epoch 1,
input_frames_total=0, all inference/geometry counters 0. That places the
failure before the RGB callback. It does not prove a particular DDS cause.
Fast DDS 2.6 defaults to a 512 KiB SHM segment, which may drop multi-MiB
images. Replay alone now uses a 64 MiB SHM profile (+ UDP discovery) on
both participants and requests reliable RGB/depth/info and trace QoS via
an opt-in C++ parameter. All live QoS defaults remain untouched. The
controller checks the pipeline input endpoint QoS and optional DDS writer
ack, then requires the original geometry ACK. No repeated RGB publication,
no frame drops hidden. Existing recording needs no conversion. Rebuild
required. Runtime behavior has not been tested in the user's ROS environment.

## Fast full-pipeline replay (clock/cache ACK v2)
The default replay now enables the opt-in replay_fast_ack parameter. A 2 ms
wall timer publishes a small reliable acknowledgement of each changed ROS
clock tick. Info and depth callbacks acknowledge only after successful cache
insertion; the controller waits for their exact acquisition stamp and optical
frame before sending RGB. This removes both the old one-second stats-timer
wait and the two fixed 15 ms sleeps, without weakening freshness, calibration,
reliable transport, or the final geometry ACK. One RGB is sent per dataset
frame. Only the identical clock tick may be retried. Live mode defaults remain
unchanged. Gzip compression level 1 is lossless, and checkpoints are atomically
replaced. The terminal reports progress, FPS, elapsed time and ETA roughly
once per second, plus a final timing breakdown in summary.json. Actual replay
FPS includes the replay loop's decompression, preparation, inference, geometry,
trace serialization and output; startup is separately measured. Older result
files remain comparable; no recorded input or model cache format is changed.
Wall-clock budgets are unchanged; different CPU/GPU scheduling or tracker
wall-clock time can still affect results. Rebuild required. Verify against the
same dataset before attributing output differences to algorithm changes.

## Automated bottleneck report
Humble timer compatibility: the replay clock timer uses a non-mutable lambda
and a node-owned last-ack timestamp. No live behavior changed.
Every completed replay now generates bottlenecks.md, bottlenecks.json and
instance_diagnostics.csv. Existing complete runs can be analyzed without
replaying or rebuilding: bash scripts/b128_replay.sh analyze benchmark_v2 V4_final.
Reports distinguish ordinary instances, inferred display and the independent
geometry audit ledger; rank measured failure reasons within each family;
list per-distance counts, frame IDs, bounding boxes, raw support evidence,
latency percentiles and slowest frames. They propose investigation directions,
not automatically relaxed thresholds or accuracy claims. Stage durations may
overlap; missing measurements are omitted. Analysis is outside replay timing.
Run python3 scripts/test_b128_replay_analysis.py for a dependency-free fixture.

## Optional synchronized replay video
```bash
B128_REPLAY_VIDEO=1 B128_METRIC_RECT=preview B128_ZOOM=off \\
  bash scripts/b128_replay.sh replay benchmark_v2 --label P1_video
```
Default remains video off. The legacy publish_debug_image topic is raw RGB,
not a rendered image; the asynchronous preview may pair different snapshot
stamps. The dedicated replay_geometry_video parameter instead publishes the
already drawn geometry panel (normally 640x360) after the actual completed
geometry trace. The controller requires exactly the same stamp and optical
frame before advancing. Left panel uses the original RGB and raw Pose/Seg
trace boxes/keypoint indices; right panel is the unmodified native geometry
panel with CAD, tower cards and inferred markers. No extra model invocation,
no live renderer, no changes to gates. VideoWriter writes replay.mp4 with
nominal dataset FPS (176 frames at 10 FPS = 17.6s); video_frames.csv retains
actual capture timestamps, including gaps. The MP4 is visually lossy and is
not an algorithm input. All frames are decoded once to verify count before
renaming the partial MP4. Missing images or encoding failure fail the run;
no duplicate or stale substitution. run.json/summary.json include video
metadata and performance_comparable=false. compare suppresses timing
comparisons with video runs. Use a separate label and run video-off for
performance acceptance. Requires rebuild and system Python OpenCV mp4v.
