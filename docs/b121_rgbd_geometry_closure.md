# B121 RGB-D geometry closure

R is an independent current ray/plane boundary measurement, not a nominal
dimension. The alternate pose route checks all four RGB-D edge lengths with
the existing nearSize tolerance, then retains the tighter reprojection,
coverage, finite surface RMS, and interior support gates. Original raw size
vetoes and legacy candidate ambiguity remain unchanged. q.edge is a fixed
model dimension, not an observed length.

When an old current CAD exists, a new fully verified R pose replaces it
only with the same nominal size, center change <=25 mm, symmetry-aware axes
within 10 degrees, and independent observed-corner RMS no worse than the old
pose by >0.5 mm. If no old CAD exists, the existing two-size ambiguity and
budget checks still apply. The selected current cube flows through normal
class/material, tower assembly, direction fallback and tracker. R corners
replace the corresponding outline corners in current geometry correspondence
input; raw plane measurements and primary orientation evidence are retained.
A failed R observation cannot change geometry. Purple R labels are drawn
only on committed current R geometry. The ordinary raw-outline rendering
remains as fallback. This is not an accuracy or FPS guarantee.

A short-lived face preference reuses the existing per-instance display track
ID, normal and center (in odom when available). It ranks current candidates
only; every accepted candidate must be measured again. History expires after
180 ms, resets with reference/display changes and cannot supply geometry.
Local RANSAC plane index is NOT a stable identity. Logged face ID denotes
the associated preference, not ground-truth face identity.

Trace fields rgbd_measure_valid, used_in_geometry, geometry_result,
plane_index, len_mm_0..3, corners_px_0..7 (native RGB u,v pairs),
candidates, edge_fit_ms (RGB line fitting only), search_init, reject_reason,
track_id and face_id. No measurement => no length or corner fields.
Old b121_rgbd_measured_edges_mm remains for compatibility.
