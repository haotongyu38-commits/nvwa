geometry_msgs/Vector3 axis_map
float64 angle_rad
geometry_msgs/Pose target_object_pose_map

# Static calibrated parallel-jaw screening, not IK or execution authorization.
bool static_grasp_screen_passed
string static_grasp_screen_reason
geometry_msgs/Vector3 jaw_axis_map
geometry_msgs/Point contact_a_map
geometry_msgs/Point contact_b_map
geometry_msgs/Point rotation_center_map
float64 jaw_opening_m
float64 required_lift_m
