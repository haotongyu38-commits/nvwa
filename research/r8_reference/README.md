# R8 reference — source preserved in nvwa_update

The formal NVWA implementation uses **C++17 only**.

Historical R8 8-keypoint PnP (Python), dataset experiments and 30-type taxonomy are **not copied into the new NVWA branch**. The original sources and tests remain safely in the separate, unmodified `haotongyu38-commits/nvwa_update` repository and in this project's Git history before the C++ migration.

C++ adaptations are under `nvwa_common/include/nvwa_common/`: geometry, plane_geometry, corner_matcher, pose_fusion, yolo_pose, field_localization and related tests.

R8's historical 30-structure table is not equivalent to the requested 34 competition states. Official V3 taxonomy requires explicit verification; do not silently invent four categories.
