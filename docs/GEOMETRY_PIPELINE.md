# C++ RGB-D geometry: actual implementation and next interfaces
## Production source
nvwa_common/include/nvwa_common/plane_geometry.hpp
- ransacPlane(): deterministic plane consensus, rejects degenerate samples, refines using PCA eigenvectors
- extractPlanes(): repeated inlier removal with original-index remapping
- planeIntersection(): line from two reliably nonparallel planes
- intersectLines(): nearest 3D point of two lines when skew distance <= tolerance
- geometry.hpp: triple-plane corner, R8 bottom-centered 8-corner CAD model, SE3 Kabsch corresponded point fit
- placement.hpp: conservative convex green-region containment, projected all eight cuboid vertices
- ball.hpp: known-radius depth sphere center with goodness/conditioning

## Required measurement chain (not all yet implemented)
1. Azure Kinect aligned RGB/Depth calibration and timestamp validation
2. YOLO11n-Pose C++ TensorRT bbox + ordered 8 image keypoints
3. Depth ROI foreground mask (avoid background planes), downsample + flying-pixel rejection
4. ransacPlane / extractPlanes of actually visible faces; pairwise planeIntersection
5. Convert line intersections or triple-plane matches to 3D observed corners only where geometrically constrained
6. Associate C++ object-model vertices with YOLO image keypoints by CAD adjacency and projected corners; symmetry-aware hypothesis testing
7. Ceres SE(3) robust weighted residuals (2D reprojection, measured 3D corners, plane normal/distance, line), reject correlated double counting
8. Covariance, support ratios, plane fit error, reprojection error and pose status: UNKNOWN / PNP_ONLY / PLANE_REFINED / FULL_REFINED
9. Timestamped object pose in the RGB optical frame, then tf2 to base_link or map.

Test synthetic geometry is not camera validation. Real camera PnP/model transfer requires calibrated distortion and measured 3D ground truth.
