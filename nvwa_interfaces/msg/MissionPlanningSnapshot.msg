# Coherent current planning input; headers on all facts retain acquisition time.
std_msgs/Header header
uint64 world_revision
float64 remaining_s
float64 reserve_s
bool approved_inputs
bool safe_to_start
nvwa_interfaces/MissionInventoryItem[] inventory
nvwa_interfaces/MissionGoal[] goals
