# B130 native stack preview

Base e83983e. Restore the WeightedMaterialTracker header from e5d53e8
(the 500mm diagnostic association and other T4 experimental changes
are not production defaults).

No independent GUI, Python runtime, new detector, new camera driver, or
engine replacement. Use the existing scripts/b123.sh build/run three.
B130_STACK is enabled for R9 three-model mode with valid gravity;
B130_STACK=0 disables the new path.

When the original current raw YOLO mask is a plausible merged pair of
350mm BASE blocks and has no existing CAD or span lattice result, reuse
its sampled points and fitted plane normals. Fit two independent lateral
centers with shared orientation and nominal 350mm vertical separation.
Validate with the current full original mask, same-colour material,
native aligned depth first-hit rays, projected extent and support from
both layers. The two inferred candidates enter the existing cross-ROI
deduplication and display-only route, never measured tracking or
execution authorization. The original upper and lower debug panels
consume the new candidates. They are not certified objects or tower IDs.

Bound to two attempts, shared 3.5ms cooperative search budget and original
24ms geometry deadline. Individual OpenCV calls and rendering are not
hard-preemptible. Existing CADs and prior measurement gates unchanged.
Not intended for rotated-relative layers, completely invisible layers,
multiple neighboring towers or missing raw segmentation.

Tests: standalone C++17 9 offset cases + 5 negative/budget tests;
12/12 development fixtures from the six user-supplied real RGB-D frames,
using offline prepared masks and normals (not end-to-end YOLO replay).
Measured standalone core 0.40–2.48ms per fixture on the development
container, union IoU .7655–.9557. ASan/UBSan standalone pass.
The exact tested core and standalone test are committed. Original raw
data not included. ROS2/TensorRT full build, online wrapper admission,
real-time latency and independent real-scene accuracy remain unverified.

Audit: b130_stack_enabled, eligible, attempts, queued, retained, duplicate,
budget_skips, ms; per-instance reason, trials, iou, support, free.
queued = retained + duplicate is expected on completed frames.
No increase in ordinary measured CAD is claimed.
