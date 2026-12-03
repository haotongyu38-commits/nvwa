# B121 direct RGB-D metric edge measurement (v2)

Default on in scripts/b121.sh; B121_NOMINAL_FACE=0 restores legacy behavior.
Raw point cloud already uses cv::undistortPoints(uv,norm,K,D) before deprojection.
No changes to calibration, trim, masks, sample density, or physical size gates.

The old dominant-plane requirement (88% of all points, or 80% for a single
plane) is replaced ONLY in the new path by independently eligible outlined
planes (80 inliers, 6 mm plane RMS, abs normal z >= .65). Up to two candidates
per size, inlier count times view incidence orders work, not a certification
score. One TOP-hinted and one other instance may start per frame. Class only
schedules; both sizes must be resolved for new CAD, with old TOP veto retained.
Existing accepted CAD is never replaced by this experimental measurement.
Both nominal/legacy and raw outline initializations may locate real RGB edges
in a +/-12 px band; previous RGB line-fit inlier/RMS gates remain unchanged.
After independent depth-supported border confirmation (silhouette or measured
orthogonal seam), backproject actual observed corners with calibrated rays
and the current plane. Four measured edge lengths are displayed as R ...mm,
stored separately in b121_rgbd_measured_edges_mm, never overwritten by CAD.
Failed measurements retain legacy outline. True occlusion or unsupported
seams remain unknown. Nominal CAD must still reproject within 2 pixels,
meet finite-surface 78% coverage, <=4 mm inlier and <=6 mm all-point RMS.
All 350/200 constants and prior size vetoes unchanged. No forced square in
the measurement. Work is deadline checked between attempts, not preemptible;
actual frequency and absolute accuracy are not established by synthetic tests.
