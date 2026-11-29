std_msgs/Header header
uint64 sequence
string operation
string source_event_id
int32 tower_id
string task_name
uint64 world_version

# Required for reference-bound repair, not part of the STM32 V1 wire layout.
uint64 reference_version
uint64 change_event_version
