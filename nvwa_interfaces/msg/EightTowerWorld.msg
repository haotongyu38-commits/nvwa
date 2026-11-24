std_msgs/Header header
nvwa_interfaces/TowerState[8] observed
nvwa_interfaces/TowerState[8] finished_reference
bool[8] observed_fresh
bool[8] reference_exists
bool[8] unresolved_change
uint64 world_revision

# Advisory only; requires current task/geometry/MCU authorization separately.
string[8] repair_suggestion

# Confirmed event revision bound to the current finished reference.
uint64[8] change_event_version
