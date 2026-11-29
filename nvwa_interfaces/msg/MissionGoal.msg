# Reviewed goal plus fresh destination and planner evidence; no default scores.
std_msgs/Header header
string goal_id
string task
int32 target_id
string rule_id
string target_up_color
string repair_action
string[] objects
float64 expected_score
float64 success_probability
float64 travel_s
float64 operation_s
bool approved
bool destination_verified
bool destination_empty
bool reachable
bool hardware_ready

# Required for automatic Mustika plans: measured destination bounds in map.
string destination_id
geometry_msgs/Point destination_min
geometry_msgs/Point destination_max
float64 radius_m
bool measured_destination
