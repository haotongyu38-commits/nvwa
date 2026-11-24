# Camera acquisition timestamp and original image pixel coordinates.
std_msgs/Header header
uint64 observation_sequence
uint32 image_width
uint32 image_height
float32 center_u_px
float32 center_v_px
float32 target_u_px
float32 target_v_px
float32 error_x_px
float32 error_y_px
float32 confidence
bool valid
string reason
