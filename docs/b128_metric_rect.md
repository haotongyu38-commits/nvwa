# B128 metric-plane rectangle preview (S1 follow-up)

Capture FAR_S1, local 3260fc9, 963 geometry frames: 2774 instance rows.
At 2–2.5 m: CAD 173/1535, lattice 811/1535; at 2.5–3 m CAD
26/132, lattice 56/132 (56/106 among non-CAD rows). Of 1009 lattice
rows, 1000 have two cells. No full three-layer tower. No 3–4m sample.
350mm sub-gates at 2–2.5m: ORTHO 380, EDGE_LENGTH 221,
SIDE_SUPPORT 192, CAD_FIT 103. These counts are not ground truth.

Do not replace the S1 local lattice implementation. It was not available
on the remote at authoring time. Cherry-pick this independent commit
onto the local tested S1 revision; do not reset to origin/128test.

B128_METRIC_RECT=off (default), shadow, preview. Only failed current RAW_MASK
instances, z >= 2m, no clipping or >400mm supported outline/span.
Bounded two attempts, only before 18ms; accept before existing 24ms
deadline. Fit metric rectangle on current existing plane, independent of
network labels; require measured extents near 200/350, all 4 sides and
corners, >=12/16 interior, full cloud coverage >=.85, native mask
coverage >=.90, predicted coverage >=.85, IoU >=.82. Reject ambiguity.
No extra RANSAC, no nominal grid decomposition, no threshold change in
existing paths. Keep inferred and NOT_MEASURED; never promote to
verified tower slots, never use for actuation. The original CAD counter
includes inferred proposals; evaluate b128_metric_rect_preview separately.
Raw models and near CAD remain untouched. Shadow adds runtime work but
does not alter candidates. Preview may replace a later inferred lattice
display with a stronger single-object proposal; no automatic promotion.

New diagnostic fields b128_metric_rect_*: per-instance reason, z,
extent, support, cloud coverage, silhouette IoU and preview flag; frame
attempts, supported and drawn (proposal count, not render count).
Regression fixtures for 200/350mm rotated frontal face, empty/merged
mask, top veto, near and background-contaminated cloud. Build and run
CTest locally. Full ROS2 build, replay, and hardware tests not executed
remotely. Record controlled same-scene off/shadow/preview if needed;
inspect the newly proposed boxes before considering any change to
verification. No claim of measured accuracy based on inferred outputs.

## V2 gate and diagnostics repair
Capture 2b753ec: 579 frames / 1874 b53 instance rows, 578 frames with
zero supported; one frame missing metric fields. 972 combined skips,
43 missing fields, 187 pre-call BUDGET, 672 actual calls including 81
DISTANCE returns, leaving 591 far validation calls. 443 PLANE_SUPPORT,
110 METRIC_SIZE, 15 NO_SUPPORTED_RECT, 14 METRIC_EXTENT, 9 RECT_SUPPORT.
Original reason and plane fraction were overwritten in the plane/size
loop; these counts cannot establish which exact residual gate failed.
New: max examined fraction, selected plane fraction/RMS, deepest failed
stage, separate PLANE_RMS, 20% support (80 samples unchanged). TOP
admission upper 265mm, not 310mm implied by .55*200; BASE upper 542.5mm.
Temporary lower TOP rim is the existing depth band, not a new noise
curve: range_noise.hpp and local 2b753ec are absent on remote. Unify with
that local helper after its signatures are available. Upper bounds only
admit hypotheses; all cloud/side/corner/mask gates remain unchanged.
Metric distance prechecked; separate five skip reasons and distance.
Experiment shares 4 total attempts with far-mask, old far-mask cap 3
retained, 21ms common admission deadline; existing 24ms completion check
unchanged. Far-mask retains precedence; count budget may still bind;
shared budget also counts far-mask calls at 1.5-2m, so check near recovery
regression. OFF path retains old far-mask cap and deadline. R9 only;
ordered gate always NON_INDEPENDENT_MASK for accepted metric proposals.
Inferred-only filtering before tower assembly remains required. Do not
claim successful hardware or complete tower detection from this change.
Tests added to existing fixture. Full CTest needs local ROS2/OpenCV/Eigen.
