std_msgs/Header header
uint32 detection_index
uint8 class_id
float32 detection_confidence
sensor_msgs/RegionOfInterest bbox
geometry_msgs/PoseWithCovariance pose
string quality
float32 reprojection_rmse_px
uint8 measured_3d_corner_count
bool pose_valid

# Number of detections in this acquisition after NMS; zero means unknown legacy source.
uint32 frame_detection_count

# Actual aligned depth compared to the predicted visible CAD silhouette.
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

# Independent fitted planes and geometrically supported three-plane corners.
uint8 fitted_plane_mask
uint8 measured_corner_mask
float32[6] fitted_plane_rmse_m
float32 measured_corner_rmse_m

# Signed aligned-depth acquisition time minus RGB keypoint acquisition time.
float32 depth_time_offset_ms
bool depth_frame_matched

# Raw rectified pixel observations and real three-plane intersection points.
# Indices refer to this detection's raw CAD frame, not canonical map orientation.
bool rectified_evidence
float64[4] rectified_intrinsics
uint8 evidence_keypoint_mask
geometry_msgs/Point32[8] evidence_pixels
float32[8] evidence_confidence
std_msgs/Header depth_acquisition_header
geometry_msgs/Point[8] measured_corners_camera
