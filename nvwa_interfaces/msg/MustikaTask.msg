std_msgs/Header header
uint64 mission_sequence
string operation_id
string destination_id
geometry_msgs/Point destination_min
geometry_msgs/Point destination_max
float64 radius_m
bool measured_destination

# Required when the shadow is bound to the main mission selection.
uint64 world_revision
int32 target_id
