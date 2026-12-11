# B130 V5: current RGB seam + per-layer measured depth spans

## Evidence and limitations

Capture 20261211_214929_19755, commit 7ea4a6d: 25 complete native
RGB-D captures and 1127 unique geometry trace frames. New stack cells
queued/retained/rejected 2880/2022/858 (70.21% retention). Previous
different trajectory retention 61.52%; this is not a paired recall
comparison. Upper measured/partial/inferred drawing counts 1250/297/2344.
Wrong-size reported coasts zero. Geometry p50/p95/p99 13.867/19.195/22.686ms.
426 distinct base-contact exceptions; 80 stale cross-size replacements.
665 conflicts were current measured 350mm rows; preserve them.
154 blockers were 200mm inferred lattice cells with no independently
measured TOP and no upper display eligibility (L0), derived from BASE
or unknown observations. Do not give these unsupported hypotheses
priority over a current ray-validated 350mm proposal.
Blue ordinary rows failing with NO_QUAD: 424.
The 234 rank-0 blue MATERIAL_RANGE failures are below .9m; raw images
show real close towers in this part of the trajectory. They are not all
clutter. Do not introduce a new near-depth or colour rejection.
Sequences 350..1050 (701 frames; mixed distances): all-source upper
red/blue counts exactly (2,2) in 471 frames, (2,3) in 84. Red/blue
count transitions 103/229. Counts do not identify every physical
object and are not a ground-truth recall metric.

## New evidence, not a cosmetic promotion

Use the already validated stack pair only to localize the interface
search. Search actual native image luminance over 15 stations and
25 offsets on a visible lateral face. Require a coherent step/dark
groove (>=9 stations), contrast >=6 and >=3x off-band control, and
current same-material, valid depth on both sides. Project with the
existing camera intrinsics/distortion via OpenCV. Partition the actual
current sparse RGB-D samples by the observed image seam, not by a
nominal 350mm height cut. On a nearby face plane, use a broad 500mm
search window; compute trimmed raw width/height. Require >=60 samples,
width .29-.40m and height .28-.40m for independent *partial* size
evidence. These are hypothesis-guided observations, not independently
certified full six-DOF pose, seam semantics or complete CAD.
Keep every B130 candidate inferred/NOT_MEASURED and outside measured
tracking, tower assembly/certification and execution. A valid observed
seam plus metric span may use existing orange L2 PARTIAL / NOT FULL
display, otherwise retain L1 gray. Never promote to L3. No changes to
the original measured path, camera, models, viewer, yellow wire policy,
or hold time. Extra measurement follows both-colour stack search; max
2 pairs, 1.8ms cooperative allowance inside original 24ms deadline,
not a hard-preemptible bound. Existing stack timing includes this work;
separate seam_ms is logged. B130_EVIDENCE_V5=0 disables both new
measurement and lattice competition policy.

## Development tests

Exact new standard C++17 seam core passed 8 assertion cases including
uniform image, coherent groove/step, incoherent texture, missing side,
actual near-size point spans, short span and insufficient points.
ASan/UBSan synthetic core passed.
On the uploaded 25 raw captures, reconstructed the material masks,
native sparse depth samples and projected seam profiles using OpenCV
Python bindings from logged accepted stack poses. The same compiled
C++ core processed 40 candidate face profiles, covering 17 red and
17 blue pairs; red 2/17 pairs had a supported seam and 4 layer spans
passed, blue 11/17 pairs had a supported seam and 20 layer spans
passed (10 lower, 10 upper). This is conditional on existing
successful stack proposals; no independent accuracy, full CAD or
end-to-end replay claim. Red seams are often genuinely weak.
The online C++ adapter uses bilinear raw luminance and identical
core predicates; full adapter/ROS2/TensorRT compilation and online
timing are not verified in the development container. Add CTest
for both standalone core and synthetic native RGB-D adapter.
Audit: seam_attempts/layers/ms/budget_skips, per-layer result, hit
count, offset, contrast/control, face axis/sign, sample count and
actual width/height. Separate lattice200_replaced counter.
