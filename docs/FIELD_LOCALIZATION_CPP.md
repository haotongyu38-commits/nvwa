# Field feature localization (C++17)

This module estimates map←odom planar correction based on corresponded field points and signed 2D lines. It is independent of Python, LiDAR vendor drivers and ROS 2 message types.

**Verified assumptions:** map and observation frames are planar XY; the initial guess is from Point-LIO plus a prior global correction; matching of each observation to a unique known map landmark has been verified; signed normals are consistently oriented.

The solver uses Gauss-Newton with Huber weighting and a 3×3 observability check. If the normal matrix is rank deficient, it returns PARTIALLY_OBSERVABLE and does not claim an absolute field pose. A single stair-edge line cannot determine longitudinal position. Two non-parallel identifiable edges may constrain a planar pose. Fixed pillars, ramps, levels and walls can be represented by the appropriate observed point/line geometry *after association*.

**Important limitations:** This is NOT a full 3D point-cloud global localizer, does not optimize roll/pitch/z and does not perform data association automatically. In real navigation, multi-hypothesis matching, timestamp TF alignment, 6DoF factor fusion, uncertainty covariance, and safe map→odom ownership are still needed.

Synthetic C++ tests exercise full position recovery and partial-observability rejection.