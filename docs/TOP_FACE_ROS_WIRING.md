# BR top-face semantic observation (C++17)
nvwa_br_top_face joins /br/vision/cuboid_poses, /br/vision/cuboid_keypoints, and original RGB image by camera frame, timestamp tolerance and frame-scoped detection_index.
It only processes top200 (class ID 2), checks optical top-plane facing, validates four top-surface keypoint confidence, rectifies top face and detects relative red/blue direction via OpenCV.
Output /br/vision/top_face_observations contains TopFaceObservation, timestamp, pose and orientation relative to **R8 CAD corner order**. Missing top view, uncertain orientation, stale frame or missing keypoint association produces no positive orientation claim. Use world model to associate site via map TF.
Important: TOP_FACE orientation is relative to R8 model axes. If 90-degree model yaw is ambiguous, red-left/right cannot alone prove a world direction. Do not trigger tower repair from this topic without verified CAD correspondence and stable site/structure orientation.
