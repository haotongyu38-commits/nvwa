std_msgs/Header header
int32 tower_id
int32 site_id
string[] layers_bottom_to_top
string top_orientation
geometry_msgs/PoseWithCovariance observed_pose
float32 confidence
uint64 state_version
bool verified

# Set only on a completed-task reference; zero/empty for ordinary observations.
uint64 build_mission_sequence
string build_operation_id

# Earliest acquisition used by the verifier's current confirmation window.
# Must be after manipulation completion for post-action verification.
std_msgs/Header first_evidence_header
