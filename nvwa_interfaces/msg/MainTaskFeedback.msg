std_msgs/Header header
std_msgs/Header first_evidence_header
uint64 sequence
uint64 world_revision
string identity
string task
int32 target_id
bool healthy
bool completed
bool hardware_confirmed
bool vision_confirmed
bool actuator_stopped
bool empty_tool_confirmed

# Actual physical action completion, before the first independent visual evidence.
std_msgs/Header action_completion_header
