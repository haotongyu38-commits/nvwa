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
