# B130 V2: TOP/base separation and fresh wire rendering

Evidence: user capture d742d3e, 36 complete RGB-D frames, 1621 unique
geometry traces. Red/blue material pair acceptances 1150/400; retained
cells 1305/686. Blue rank-0 proposals when a TOP detection was present:
507 MATERIAL_HEIGHT, 41 HEIGHT, 2 CURRENT_TWO_LAYER. The old model
mistakes the blue half of TOP200 for part of the nominal 700mm stack.
In raw frames 1011,1042,1072, excluding actual TOP pixels and separating
dark blue from cyan tabletop brings sampled height from about 880,885,881
mm to 691,685,697 mm (OpenCV reference probe; exact C++ quantile may differ).
The probe finds at least one plausible blue region (150+ samples, .9–4m,
height .595–.805m) in 17/36 old versus 23/36 new frames, not a CAD
acceptance or ground-truth recall measurement. The 36 include startup,
near, cropped and camera-motion frames. The current TOP masks in those
three frames pass the new physical apparent-size and valid-depth gates.
This is a proposal/entry repair; all downstream validation is unchanged.
New strict blue proposal uses H100..140, S>=110, falling back to broad
colour when no strict regions are found. Only current raw TOP masks with
score>=.5 and metric projected dimensions .10–.32m, sufficient valid
depth, and range .9–4m are excluded. TOP masks are not erased from the
detector or original geometry pipeline.

Latency evidence: geometry P50/P95 10.255/15.339 ms. Upper/lower render
sequence difference zero in 3221 usable events. Legacy coast cumulative
1092 successes. A coast stores a smoothed historical optical-frame
cube; without motion compensation its wire cannot follow a moving camera.
B130_FRESH_WIRE removes that historical 3D wire and draws the current
raw mask contour as a dashed colour observation when available.
Current CAD nominal yellow wire uses the raw current projection, not
the display Kalman mapping. Other measured marker, identity and tower
certification paths stay unchanged. This deliberately trades an
unsupported old 3D outline for a current 2D contour, not new measured
3D geometry. It does not eliminate sensor/GUI latency or guarantee
continuous CAD during lost observations. B130 stack wires already use
same-frame CAD and remain inferred. Legacy upper inferred tier uses
observed red/blue colour rather than gray, with the same admission.

Controls: B130_MATERIAL_V2=0 reverts TOP exclusion/strict blue proposals;
B130_FRESH_WIRE=0 restores previous lower-panel wire rendering.
B130_STACK=0 still disables B130 stack recovery. All new runtime code C++;
no SAM/FoundationPose integration. CTest added TOP-exclusion and cyan
clutter regression. OpenCV reference probe executed on raw captures;
full C++/ROS build, unit tests and live tracking effect remain unverified.
