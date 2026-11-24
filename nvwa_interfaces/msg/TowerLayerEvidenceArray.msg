std_msgs/Header header
int32 tower_id
int32 site_id
string[] expected_layers_bottom_to_top
nvwa_interfaces/TowerLayerMeasurement[] measured_layers_bottom_to_top
geometry_msgs/PoseWithCovariance tower_pose_map
bool known_site
bool camera_to_map_tf_verified
bool complete_visible_area
bool top_surface_horizontal_verified
string upward_top_color
bool upward_top_color_measured
string evidence_origin

# Semantic color can be inferred from side/bottom evidence; never mark it directly measured.
string semantic_up_color
string semantic_color_source
geometry_msgs/Vector3 red_axis_map
