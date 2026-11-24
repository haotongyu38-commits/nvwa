# BR C++ GPU → per-instance keypoints → RGB-D pose output
1. nvwa_br_tensorrt subscribes /br/camera/color/image_raw (RGB8/BGR8), raw TensorRT 10 inference, publishes /br/vision/cuboid_keypoints with frame stamp, model class ID, detection_index (frame-scoped), 8 ordered pixel keypoints, confidence and bbox.
2. nvwa_br_pose_fusion consumes 8 keypoints + BR RGB CameraInfo + aligned Depth. PnP initial estimate, optional RANSAC 3-plane geometric corner, one-to-one correspondence and robust 6DoF refinement.
3. /br/vision/cuboid_poses now carries CuboidPose with *per detection* index and original class, confidence, pose source quality and error. Old /br/vision/cuboid_pose remains compatibility-only; it does NOT preserve detection identity.
4. Detection_index is only stable **within one image timestamp**. Long-term tracker must NOT confuse it with tower_id, and must associate map-frame 3D observations across frames.
5. Because BR cameras are different hardware, their RGB, depth and CameraInfo must be from the same camera. Remap in launch rather than mixing Azure color with D455 depth.
6. PnP with nonzero distortion does not enter pinhole-only 3D fusion; it uses OpenCV distortion-aware PnP.
7. Explicitly NOT validated: actual trained engine format, GPU TensorRT compilation, camera connections, end-to-end runtime timing or geometric accuracy.
