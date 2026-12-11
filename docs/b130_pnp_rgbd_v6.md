# B130 V6: independent indexed PnP, RGB-D validation, unified upper evidence

Baseline 65394f1; capture 20261211_221620_26525. Geometry trace has
1691 available frames (rotation gaps); 48 native RGB-D samples.
Ordered PnP attempted 1363 times and refined zero. This is not proof
of an incorrect keypoint order. B123 index contract remains verified
R9_CAMERA_YAW_CYCLIC with mapping 8,4,2,6,7,3,1,5.
The existing ordered refinement limits/acceptance are unchanged;
log the failed stage, aligned RMS/margin, step and depth metrics,
and save raw associated keypoints in capture mode.

New path runs only on missing-current-CAD raw-mask observations at
1.5–4m, with matching class, verified engine/order manifest and
current depth. OpenCV AP3P (three points) or SQPnP (four or more)
produces rigid hypotheses. Reject distinct geometrical near-ties;
cube symmetry is not arbitrary point permutation. Validate actual
optical ray entry, depth support, interior/free-space conflicts,
projected mask IoU, material and reprojection. Test original roots,
bounded depth translation and independently observed plane anchoring
with short in-plane turns. Do not require a complete FaceOutline.
No use of historical pose as current evidence. New result is always
inferred/NOT_MEASURED, display-only; a supported observed face span
is partial evidence only. A full validated nominal volume may draw
the existing occlusion-aware yellow wire. Same-cell partial evidence
can attach to a matching existing stack cell without changing its
geometry. Do not change measured CAD, task assembly, authorization,
model, topic, UI layout, or hold time.

Budget: after existing material/geometry work, at most two attempts,
3.2 ms cooperative total, existing 24 ms deadline unchanged. OpenCV
calls are not hard preemptible. PnP is not guaranteed an attempt
every frame; budget skips are logged. The candidate search requires
a complete evaluation before retaining a result.

Upper panel: collect candidates, sort measured > partial > inferred,
suppress only lower-tier duplicates with comparable boxes, class and
depth; when both current 3D centers exist also check size and separation.
Keep separate layers and distinct depths; no changes to measured rows.
Purple plane edges: each face's corners projected once, no shared
endpoint slots; default suppress outlines longer than .40m, which
often represent merged material surfaces rather than one cube.
B130_RAW_PLANE_OUTLINES=1 shows the large raw plane outlines, without
restoring cross-face endpoint filtering. White measured intersection
edges and yellow nominal CAD retain their existing semantics.
B130_PNP_V6=0 restores previous solver/upper drawing/outline policy.
Capture counters include attempts, roots, depth/mask gate passes,
support, retained, duplicates, face updates, and actual upper draw
decisions. Existing measured counters exclude the new preview.

Development evidence: exact standalone C++/Eigen depth and overlap
core (blob 4a362dc) compiled and passed 17 assertions. Offline check
used 38 stored PnP pose seeds and native RGB-D/masks from the user's
capture. Uncorrected seeds or translation alone passed zero of the
strict depth checks. Plane anchoring plus short in-plane turn search
yielded three strict depth+mask volume checks (two previously lacked
L3), and 16 partial face+mask checks (13 previously lacked L3).
This is a conditional sampled diagnostic, not full-pipeline recall;
the saved seeds were not a new native AP3P/SQPnP run, and the final
online reproject/material/budget/competition checks can reduce yield.
C++ OpenCV adapter and ROS integration tests added but not executed
in development container (no native OpenCV/ROS/TensorRT dev setup).
No assertion of online FPS, full CAD improvement or flicker elimination.
