# B11 Mustika perception (candidate only)

ABU official V1.1 identifies Mustika as a size-5 Mikasa V300W volleyball, approximately 210 mm diameter: https://aburobocon2027.id/wp-content/uploads/2026/10/ABU_Robocon_2027_Rulebook_V1.1.pdf . Check domestic V3 and measure actual inflated radius; no default radius is supplied. This is a single multicolored object, not five separate color classes.

Use a separately trained single-class YOLO Detect model with static batch 1, raw 5-channel float32 I/O, FP16 internal compute; no trained weights provided. Reuse the existing raw single-class bbox decoder/runtime, rejecting ambiguous or clipped detections. The CPU pose node can also accept an external MustikaDetection producer. Match rectified aligned RGB-D by camera and acquisition timestamp, initialize the sphere center from median center depth plus radius along the ray, robustly fit known-radius sphere, refine on inliers, then verify predicted first-surface ray depths, coverage, four quadrants and occlusion. Publish only optical-frame candidate center and fit diagnostics. No fabricated covariance, motor command or completion feedback.

Example with measured radius R (metres):
ros2 launch nvwa_br_pose_fusion br_mustika.launch.xml engine_path:=/path/to/mustika.engine measured_radius_m:=R

ros2 topic echo /br/vision/mustika_pose

Optional enable_mustika in br_camera_vision.launch.xml; off by default. MustikaPose.valid is geometric candidate quality, not permission to grasp. Need real ball images, model training/export, camera extrinsics, target container geometry and agreed MCU operation protocol before execution. Synthetic test checks sphere, foreground occlusion, flat background, missing depth and invalid input.
