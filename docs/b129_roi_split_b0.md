# B129 B0 — active ROI decomposition and recovery
Base 5408d48 / P2_R3_T2. 176 frames; 492/855 ordinary CAD;
near 407/576; primary geometry P95 10.991 ms; joint_accepted=0.
T2 350mm no-CAD: 59 center attempts, 32 infeasible, 3 projected_clipped.
Stop tuning dual thresholds. Infeasible also includes offset and other
preconditions; it is not proof of merged objects. T2 archive has
194 RAW_MASK no-CAD ordinary instances at >=1.5m, 81 already have
span_lattice_cells, leaving 113 potential entrants across 70 frames.
This is an upper bound before runtime budget and admission checks.

References: PCL OrganizedMultiPlaneSegmentation, Conditional Euclidean
Clustering, Open3D detect_planar_patches. Borrow adjacency/ownership
principles, not library code or a new dependency.

B129_ROI_SPLIT=1 (default off); preview mode and R9 only.
Run after original single-cube and lattice recovery, RAW_MASK, >=1.5m,
no existing cube/cells. Use original sampled pixel positions and stride,
8-neighbour connectivity with bounded depth and metric gaps. Missing
samples may fragment components; no claim that components are objects.
Up to two spatial regions and three original-plane connected patches.
Reuse RANSAC ownership; locally refit PCA and outlines; bounded fallback
RANSAC only when a depth component has no usable original plane.
Try existing strict local square fit with competing sizes and existing
span lattice (unchanged size windows, cell support and slack).
Keep all original samples for interior/free-space checks: ray-box first
intersection, support >=20, full ROI foreign <=5%, local foreign <=5%,
free-space conflict <=10%; candidate projected area supported by original
mask >=85%, red/blue material >=65%. This is precision, not parent-mask
IoU; parent may contain multiple objects. No invented full submask.
Reject inter-cell overlap via oriented SAT and cross-ROI duplicates;
prefer original candidates. All new cells inferred/NOT_MEASURED and
separated before material tracking, tower assembly and flip votes.
One extra ROI per frame, at most four cells, budget checks between
stages, 21ms work admission and 24ms result deadline. Not hard preemption.
No change to ordinary CAD paths, model weights, confidence, certification
or original recovery quota. Existing T2 flags fixed for first comparison.

Replay benchmark_v2 as P2_B0_ACTIVE, B129_DUAL_SCALE=1,
B129_DUAL_JOINT=1 B129_ROI_SPLIT=1 B129_SURFACE_AUDIT=0
B128_REPLAY_VIDEO=0 B128_METRIC_RECT=preview B128_ZOOM=off.
Run scripts/b129_roi_split_audit.py on run dir. Check frames 176/176,
no execution authorization, near ordinary CAD >=407, total >=492,
P95 <=12 ms, queued=retained+duplicate, new retained>0.
Retained hypotheses are not GT accuracy or necessarily rendered pixels
when video is disabled. Inspect video/GT before promoting anything.
If zero retained, distinguish budget, no proposals, depth conflict,
mask/material rejection; do not loosen certification or keep tuning
blindly. Coplanar touching blocks without observable boundaries remain
ambiguous and may need instance-mask refinement or better training data.
Synthetic fixtures added; full C++ compilation and replay not performed
by remote agent. 
