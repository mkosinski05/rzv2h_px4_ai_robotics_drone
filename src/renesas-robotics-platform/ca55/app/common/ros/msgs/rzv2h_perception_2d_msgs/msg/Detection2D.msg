# A single 2D object detection (capability: perception_2d). Replaces active_track_msgs/Detection.
std_msgs/Header header
uint32 class_id
string class_name
float32 confidence
# Bounding box in pixel coordinates (x_offset, y_offset, width, height)
uint32 bbox_x
uint32 bbox_y
uint32 bbox_w
uint32 bbox_h
