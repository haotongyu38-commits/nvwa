std_msgs/Header header
string source_camera_frame
uint32 detection_index
string current_up_color
string target_up_color
geometry_msgs/Pose current_object_pose_map
nvwa_interfaces/TopFlipCandidate[] candidates
bool geometry_valid
# Diagnostic only; never authorizes actuation.
bool execution_authorized
string reason

# Zero means no uniquely associated tower site.
int32 tower_id
uint64 mission_sequence
uint64 reference_version
string operation_id
