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

## V3: contact-edge support hypothesis
V2 capture 90777b6: 547 frames, 1626 b53/instance rows; 291 RECT_SUPPORT
(145 with >=3 sides, >=3 corners, >=12 interior; 43 four-sided and 102
three-sided). 848 b54/inferred_display rows are a separate diagnostic
namespace (176 RECT_SUPPORT). Zero metric previews. Missing-edge direction
was not recorded, so contact is an unverified hypothesis, not a diagnosis.
98 b53 METRIC_SIZE widths min/median/mean/max 157.5/213.85/235.28/390.6mm;
heights 178.6/244.25/243.32/361.9mm. 40 are within 150–265mm on both axes,
all have TOP veto (21 supported span, 19 multi-plane outline). No size or
veto change. Only support gate: >=3 sides, if exactly one missing it must
be the lowest optical-Y side, >=3 corners, >=12 interior. Preserve all
existing final cloud, silhouette, RMS, dimension, and timing gates.
Support field now sides,corners,interior,ground_side,side_mask. Bits 0–3
are -x,+x,-y,+y in rectangle coordinates. For exactly 3 sides, the missing
bit is 15 XOR side_mask. C3 denominator: all rows with exactly three sides
and a valid ground_side, not only accepted previews; report b53 and
inferred_display separately. The field describes the selected/deepest
hypothesis, not all plane/size trials. Optical +Y down assumes level camera;
no claim of world gravity or actual ground contact. If <70% match, revert
V3 support rule and analyze masks. Full synthetic cloud fixtures retain a
narrow corner anchor to preserve extents; separate unit fixtures verify
missing non-ground edge, interior and corner rejection, +X-normal plane
orientation at the support gate only. All outputs still inferred and
NOT_MEASURED. Full CTest and hardware replay are not executed remotely.
