string task
string identity
int32 target_id
float64 expected_score
float64 success_probability
float64 travel_s
float64 operation_s
bool legal
bool evidence_fresh
bool reachable
bool hardware_ready

# Optional generator provenance; allocation is not a physical reservation.
string goal_id
string rule_id
string target_up_color
string[] objects
string[] source_item_ids

# Required for automatic Mustika plans: measured destination bounds in map.
string destination_id
geometry_msgs/Point destination_min
geometry_msgs/Point destination_max
float64 radius_m
bool measured_destination

# Frozen repair selection provenance (diagnostic only).
uint64 reference_version
uint64 change_event_version
string repair_action
