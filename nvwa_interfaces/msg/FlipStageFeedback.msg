# Simulation / shadow feedback only. Never bridge to real motor control.
std_msgs/Header header
uint64 mission_sequence
uint64 reference_version
int32 tower_id
string operation_id
string target_up_color
uint32 stage_sequence
string phase
bool healthy
bool completed
bool confirmed

# Required by main-bound mode, not inferred from stage completion.
bool actuator_stopped
bool possession_known
bool holding
