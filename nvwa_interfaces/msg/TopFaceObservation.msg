std_msgs/Header header
uint32 detection_index
uint8 class_id
geometry_msgs/PoseWithCovariance camera_pose
string orientation
float32 confidence
float32 red_fraction
float32 blue_fraction
bool valid

# Pure visible CAD +Z face color; map-up direction must be checked independently.
bool pure_face_measured
