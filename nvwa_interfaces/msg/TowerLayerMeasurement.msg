string class_name
geometry_msgs/Point center_map_m
float32 half_extent_m
float32 confidence
float32 reprojection_rmse_px
bool rgbd_depth_verified
bool all_faces_observed

# Pose-derived diagnostics, not direct physical contact measurements.
geometry_msgs/Pose object_pose_map
float32 tilt_rad
bool support_estimate_valid
geometry_msgs/Vector3 offset_from_lower_m
float32 vertical_gap_m
float32 projected_overlap_m2
float32 projected_support_ratio

# Visible surface diagnostics; not proof of all faces or full tower visibility.
bool depth_surface_evaluated
bool depth_surface_supported
uint32 depth_expected_samples
float32 depth_surface_coverage
float32 depth_occlusion_ratio
float32 depth_surface_rmse_m

# Face order: +X,-X,+Y,-Y,+Z,-Z in the detection CAD frame.
# Supported bit i requires independently matching visible depth samples on face i.
uint8 depth_face_supported_mask
uint32[6] depth_face_expected_samples
float32[6] depth_face_coverage
float32[6] depth_face_occlusion_ratio

# Task exterior coverage is not equivalent to all_faces_observed.
bool task_exterior_observed
