# NVWA implementation status — 2026-11-23
## Ownership / deployment
- TR: independent RC-driven robot, optional monocular assistance, no MEIC LOGO PnP executable.
- BR: both Azure Kinect + RealSense D455, MID360, MEIC LOGO PnP observing the logo mounted on TR, and all tower perception/navigation.
- All new production nodes and algorithm cores use C++17, rclcpp, ament_cmake, XML launch; archived R8 Python research source is not linked to production.

## Source implemented
- nvwa_common: cuboid CAD, 3-plane corner, Kabsch, RANSAC multi-plane, plane/edge/3D corner intersection, corner DP association, robust pose optimization, aligned RGB-D ROI depth, YOLO11-Pose raw output decoder, ball sphere fit, convex green polygon test, landmark geometry, route graph, tower state transition verification and interrupt core.
- nvwa_br_monitor: fixed and completed-reference static TF, measured dynamic TF, confirmed tower-change event.
- nvwa_br_meic_logo: BR-side planar OpenCV IPPE PnP, produces only relative pose.
- nvwa_br_pose_fusion: ROS2 subscription of CuboidKeypoints, CameraInfo and aligned Depth. Produces pose with PNP_ONLY or GEOMETRIC_FUSION quality; no real TensorRT detector/publisher yet.
- nvwa_field_tools: C++ artificial field geometry to Nav2 PGM/metadata (official dimensions must be provided).

## Validation boundaries
Historical CI was green for older Python revision, NOT evidence that current C++ branch passes. Latest C++ GitHub Actions running, some earlier C++ revisions had confirmed Eigen/OpenCV compiler errors and were patched. C++ unit tests use synthetic data only; camera models and real field map have not passed real hardware validation.
Known missing: trained TensorRT engine integration; real camera inputs and distortion-aware depth preprocessing; measured keypoint index validation; box symmetry/corner candidate handling; robust actual 3D observation; tower track/world-model association; official field dimensions and verified 34 classes; full Point-LIO/Nav2/BT/ROS Action cancel-resume; low-level controller protocol. Robot motion is never enabled by current code.
