# All executable production software: C++17
BR: nvwa_br_monitor, nvwa_br_meic_logo (IPPE PnP), nvwa_br_pose_fusion (YOLO 8-keypoint PnP+depth), nvwa_field_tools (PGM map).
Shared: nvwa_common C++17 Eigen geometry, RANSAC planes, one-to-one corner matching, pose fusion, RGB-D ROI, sphere, tower state, interrupt, topology.
TR: RC remote and optional independent camera; **no MEIC LOGO estimator**. Its former TR logo ROS2 package has been removed from the production build.
CMake / colcon and XML launch. Historical Python files under research/r8_reference are strictly archival.
Next: TensorRT C++ engine runner, calibrated BR camera drivers and RGB-D synchronization, real corner/face semantic association, tracking, localization and Nav2/BT action integration. Never claim synthetic CI equals field readiness.
