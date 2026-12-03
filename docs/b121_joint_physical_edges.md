# B121 joint physical RGB-D edges

Baseline session 20261203_203507: 1564 unique geometry frames, 4703 instance
rows, 0 accepted R, 1516 attempt-limited rows. Old edge fit did run in
2990 rows despite missing search_init. 350 and 200 shared one instance
gate label. The prior two class slots prevented the second base measuring.

New default path: one class-independent physical measurement per eligible
instance, up to three actual attempts in a frame and a shared 5 ms work
budget (deadline checked between search stations, not hard preemption).
Candidate plane check precedes quota use. Existing frame freshness and
24 ms acceptance deadline unchanged. No dual size-specific RGB search.

Per-side 24-station gradient search, adaptive 16--40 pixel range, RGB peak
plateau midpoint/subpixel interpolation, current depth-boundary validation
before comparing peaks. A physical boundary needs current inside plane
support and farther noncoplanar outside or independently measured
orthogonal seam. Same-plane color transitions are negative evidence.
Lines fitted robustly in rectified pixel coordinates, >=18/24 stations,
1.25 px inlier band and <=0.85 px RMS. All four lines required; final
four-side >=9/12 RGB-D support recheck. Only then actual ray-plane corners
and metric lengths computed. Same observation used for both fixed-size
CAD hypotheses with previous size/reprojection/coverage/RMS gates and
TOP veto. Existing compatible CAD may be refined; no history geometry.

Added per-side and budget diagnostics, failed search_init, and synthetic
core and camera-adapter regression fixtures. Core C++ tests executed in
standalone harness; full ROS/OpenCV integration not executed in this
environment. No guarantee of real-camera accuracy or frequency.
