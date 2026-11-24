std_msgs/Header header
uint8 class_id
uint32 detection_index
float32 confidence
sensor_msgs/RegionOfInterest bbox
geometry_msgs/Point32[8] keypoints
float32[8] keypoint_confidence

# Number of detections in this acquisition after NMS; zero means unknown legacy source.
uint32 frame_detection_count
