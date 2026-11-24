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

# V2 task certification: distinct from all-six-face legacy evidence.
# Candidate producers must leave these false. A spatial clearance producer
# must establish the bounded task region independently of detector count.
bool task_exterior_verified
bool task_clearance_verified
geometry_msgs/Point verified_site_origin_map
float32 verified_site_radius_m

# Optical frame of the acquisition before transforming the tower to map.
string source_camera_frame

# Earliest acquisition contributing to this bounded task evidence.
std_msgs/Header first_evidence_header
