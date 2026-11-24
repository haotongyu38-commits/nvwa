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

# Six local CAD faces: +X,-X,+Y,-Y,+Z,-Z. UNKNOWN if not observed.
string[6] face_colors
float32[6] face_confidences
int32[] red_face_hypotheses

# Red direction of mixed face in local CAD face indices; -1 = not established.
int32[6] mixed_red_direction_faces
