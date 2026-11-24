std_msgs/Header header
uint64 sequence
uint64 world_revision
string identity
string task
int32 target_id
float64 utility
string phase
bool execution_authorized
bool diagnostic_only
string reason

# Frozen automatic material recipe (diagnostic only).
bool automatic_plan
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
