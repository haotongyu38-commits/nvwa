std_msgs/Header header
uint64 mission_sequence
string operation_id
uint32 stage_sequence
int32 target_id
string object
uint32 detection_index
int32 face_index
geometry_msgs/Point center_map
float32 center_u_px
float32 center_v_px
float32 error_x_px
float32 error_y_px
bool valid
bool diagnostic_only
bool execution_authorized
string reason

# Required to match the frozen allocation in automatic diagnostic mode.
string source_item_id
