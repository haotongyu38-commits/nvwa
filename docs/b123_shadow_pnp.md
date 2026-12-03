# B123 — 8-point PnP, shadow only

Base: b121 @ 2f669d3b234b0e435da3867322ac01f88f595baa.
No existing CAD, rendering, tracking, class fusion, nearSize, TOP veto,
metric_full, or action gates are changed. No PnP return value is consumed
by production. The old geometry and task publications happen before a
bounded two-job CPU mailbox receives immutable current acquisition data.
If overloaded, emit SHADOW_QUEUE_FULL, not silent omission. Shadow runs
only on completed geometry acquisitions, not dropped camera frames.
It may consume CPU; verify real throughput separately.

## R9 label provenance and order

Training source: build_r9_cube_keypoints.py, 2026-11-30, canonical(o,C)
and self-test (lines 207–213); actual label construction lines 261–262
applies perm to the original eight points. Canonical P0 is nearest
horizontal bottom corner, P1..P3 cycle in positive yaw, P4..P7 correspond
to the four top corners. The original sign order is
(-,-,-), (+,-,-), (+,+,-), (-,+,-), (-,-,+), (+,-,+), (+,+,+), (-,+,+).
R9 runtime reads channels 5+3*k,6+3*k,7+3*k without reordering.
This is a camera-view canonical order, not a fixed absolute object yaw.
Using the task's center-origin vertex numbering (1..8), the yaw-zero
representative maps kpt indices 0..7 to 8,4,2,6,7,3,1,5.
Four proper cyclic permutations are considered. In exact arithmetic
they yield identical reprojection, center and silhouette; the result
is ambiguous in yaw, not four independently distinguishable poses.
B123_KPT_ORDER=R9_CAMERA_YAW_CYCLIC declares the known current
r9_cube_kpt8_roi_fp16.engine training contract; other engine names or
UNDEFINED reject with KPT_ORDER_UNDEFINED. Engine weights themselves
are not available in this checkout; do not apply that declaration to
a replacement model without checking its training label convention.

## Solver and comparison
* 350/200 mm known models, center origin; select size only when the
  original matched detector and Seg agree on size (base colors may differ).
* Use same ROI association originally used to generate R9 keypoints,
  not a reconstructed mask or later fusion match. No associations added.
* Confidence >=0.5, finite native RGB in-frame points only; at least four.
* solvePnPRansac 100 iterations, 3px, 0.99 confidence, LM on inliers.
  Require >=4 points within the original 3px gate after refinement and
  all eight physical vertices in front of camera.
* Calculate errors for all eligible observed points including outliers,
  never invent errors for absent/low-confidence corners. Count group 4..8
  is the actual input point count, with inlier count separately reported.
* Compute four yaw-equivalent candidates by proper model-frame rotation;
  compare all-point RMS, report best and second-best within 10% (numerical
  tolerance for exact zero). Numerical valid=true means a solved geometry
  equivalence class, NOT unique pose or readiness for action. AMBIGUOUS
  is recorded even with valid=true, since yaw is not uniquely determined.
  Other possible physical planar/mirror ambiguities are not certified
  resolved by yaw enumeration. No automatic acceptance based on IoU.
* Project the six faces and rasterize the camera-facing union in RGB
  native grid, compare the original binary Seg mask (nonzero foreground).
* Front normal is the most camera-facing solved face; compare to the
  largest current RANSAC plane, ignoring plane normal sign. In a multi-face
  scene the dominant measured plane can differ from the chosen front.
* Legacy center from same raw mask's current non-inferred CAD, before
  render filtering. Missing plane, center or mask comparison = "--".
* No current legacy geometry is required for the shadow solver.

## Run
From a clean ROS Humble shell:
```bash
git fetch origin b123
git worktree add /data/workspace/nvwa_b123 b123
cd /data/workspace/nvwa_b123
mkdir -p models
ln -s /data/workspace/nvwa_b56/models/b56 models/b56
bash scripts/b123.sh build
bash scripts/b123.sh test
B121_TRACKING=1 bash scripts/b123.sh run three
```
Use the existing debug recorder for a 60-second stationary-tower /
moving-camera run; stop with Ctrl-C. Inspect latest.jsonl.gz:
```bash
python3 scripts/b123_shadow_stats.py debug/b54/latest.jsonl.gz --out /tmp/b123_shadow_rows.jsonl
```
If the local branch is not present, use
git worktree add -b b123 /data/workspace/nvwa_b123 origin/b123.
If a model symlink already exists, leave it intact.

## Log and analysis contract
Separate diagnostic arrays on /br/diagnostics/b54_trace contain
b123/shadow/frame (sequence, timestamp, queue status) and one
b123/shadow/instance/N per original Seg instance. A no-instance sentinel
has the same 13 required fields. Failure values are "--" for unavailable
measurements, explicit false/zero as appropriate, and reject_reason.
Extra reasons: KPT_ORDER_UNDEFINED, CLASS_CONFLICT, NO_SEG_INSTANCE,
SHADOW_QUEUE_FULL, SHADOW_EXCEPTION. Numerical valid=true is not a
unique orientation. Metrics are evaluated only on numerical solved
instances, with separate n for each measure, both instance/frame rates,
and point-count/nominal groups. Stats never fill missing data.
No live ROS, camera or TensorRT verification performed in this checkout.
