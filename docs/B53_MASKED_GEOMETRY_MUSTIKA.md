# B53-05/07 masked geometry and Mustika host verification

## B53-05 opt-in geometry recheck

br_masked_geometry consumes existing CuboidPose, diagnostic Seg batches,
aligned depth and rectified CameraInfo, one configured optical frame per
instance. It requires exact acquisition stamps, matching dimensions, explicit
verified pixel grid and actual ordered Seg manifest/mapping (-1 for classes
not describing an individual cuboid). Existing br_pose_fusion remains
unchanged; no new pose authority or action authorization.

```bash
ros2 run nvwa_br_pose_fusion br_masked_geometry --ros-args \
  -p optical_frame:="$FRAME" -p pixel_grid:="$GRID" \
  -p verified_same_pixel_grid:=true -p seg_class_names:="$SEG_CLASSES" \
  -p seg_to_pose:="$SEG_TO_POSE" -p seg_topic:="$SEG_TOPIC" \
  -p depth_topic:="$ALIGNED_DEPTH" -p info_topic:="$CAMERA_INFO"
```

All variables must be taken from actual running producers. SEG_CLASSES and
SEG_TO_POSE are ordered YAML arrays. Do not map 34 tower combinations to
3 block classes by number. Use distinct node names and diagnostic output
topics for different cameras. No changes to original AprilTag project.

The node checks unmasked depth against the proposed CAD surface before
fitting mask-selected depth. A mask cannot hide occlusion. Three-plane
corners require actual visible support; top color orientation remains
unverified. Exact CameraInfo/depth stamps may require upstream camera
configuration; no fallback to latest unrelated acquisition. Bounded cache
of eight acquisitions may drop frames under heavy model latency; measure
actual throughput. Diagnostic only, not integrated into task authorization.
ROS compile and smoke test are still open.

RLE decoder and original-grid mask bounds tested locally using g++ C++17
-Wall -Wextra -Werror. Verified blob e0e4cdaf5f849107690e5367d922dc68f4efeebe
and test dd7ef47361abaa43338ce0c57ae1bc01cf8c8a24. Rendered cuboid recheck
fixture registered in Geometry and CTest; not yet executed here.

## B53-07 Mustika radius mismatch regression

On the previous algorithm, a perfect synthetic 105 mm sphere at 0.5 m
was incorrectly accepted with 70 mm radius, with center error 42.7285 mm
despite predicted-ray coverage 1.0. Exact perspective tangent bounds now
account for off-axis displacement and tighten the lower predicted-to-box
extent ratio from 0.65 to 0.8; upper ratio 1.4 and existing residual,
occlusion and support gates unchanged. This stricter heuristic may reduce
real recall when detector boxes are oversized; validate on held-out data.
It does not replace actual measured inflated radius.

```bash
g++ -std=c++17 -O0 -g0 -UNDEBUG -Invwa_common/include -I/usr/include/eigen3 \
  nvwa_common/test/test_mustika_distances.cpp -o /tmp/mustika_distances
/tmp/mustika_distances
```

Actually executed in isolated Linux using existing CasADi-bundled Eigen
headers (no system install). All four synthetic distances 0.5/0.8/1.2/1.5 m
passed, half-occluded, zero-depth and 70 mm wrong-radius fixtures rejected
at each distance. The original test_mustika_fit also passed. Exact blobs:
- mustika_fit.hpp 7749a09cf6f876f4d5a4c8963842494abc16bced
- test_mustika_distances.cpp 5e3c65b204dd104b20100f0ea5bb005c47d5504e
- test_mustika_fit.cpp 934829bb2263b50c97fff1a2f9ddcab3a730edcb
- ball.hpp 1250791d9b202909277de7cbb63d1854b238bfc7
- rgbd.hpp c1a004edc7f5154307bc81616ebc49b2c778bc83
- pose_fusion.hpp dde6d990ccc925d62b6b032e1fa9ddd8dafca92f

These are noise-free synthetic checks, not real accuracy results.
Existing rendered ROS Mustika integration cannot run locally without ROS.
Actual trained model, calibration, measured radius, real independent samples
(30 per planned distance), TF and physical fixture checks still required.

## CI status

Previous dafff529: fast and geometry success (run 45809504925);
Humble run 45809504944 cancelled, not passed. Latest new commit CI not
confirmed. Original archive SHA256 unchanged:
092e41ceb84022acf54c971bcfcac567940d4aa516925e496515a44dc660d9e5.
