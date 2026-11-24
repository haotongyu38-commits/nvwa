# Diagnostic bounded multiview evidence; never authorizes verified tower state.
std_msgs/Header header
int32 site_id
std_msgs/Header first_observation_header
uint32 frame_count
uint32 distinct_view_count
string[] layer_classes
# Masks are expressed in the first frame's per-layer CAD axes, not latest axes.
uint8[] accumulated_face_masks
geometry_msgs/Pose[] anchor_object_poses_map
string directly_measured_up_color
bool candidate_valid
string reason

# Semantic color can be inferred from side/bottom evidence; never mark it directly measured.
string semantic_up_color
string semantic_color_source
geometry_msgs/Vector3 red_axis_map
