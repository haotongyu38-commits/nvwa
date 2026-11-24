std_msgs/Header header
nvwa_interfaces/TowerState state
bool all_layers_visible
bool geometry_consistent
bool coordinate_frame_verified
bool top_semantics_verified
bool occlusion_free
float32 reprojection_rmse_px
string evidence_source

# Earliest acquisition contributing to this bounded task evidence.
std_msgs/Header first_evidence_header
