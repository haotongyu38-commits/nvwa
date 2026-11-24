# Candidate sphere center in the acquisition optical frame; not an actuator command.
std_msgs/Header header
geometry_msgs/Point center_camera
float32 radius_m
float32 confidence
float32 depth_skew_ms
float32 surface_coverage
float32 occlusion_ratio
float32 surface_rmse_m
float32 information_condition
uint32 expected_samples
uint32 matched_samples
bool valid
string reason
