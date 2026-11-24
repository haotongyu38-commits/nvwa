# Must be produced by an agreed real controller/mission adapter.
# Not compatible with the legacy V1 wire protocol; no adapter is implied.
std_msgs/Header header
uint64 mission_sequence
int32 site_id
string operation_id
bool controller_healthy
bool command_received
bool operation_completed
bool physical_result_verified
bool actuator_stopped
