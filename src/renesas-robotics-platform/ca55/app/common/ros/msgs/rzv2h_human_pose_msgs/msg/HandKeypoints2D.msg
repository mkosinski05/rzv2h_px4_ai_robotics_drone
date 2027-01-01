# 2D hand keypoints (e.g. MediaPipe 21). Replaces gesture_msgs/HandKeypoints.
std_msgs/Header header
uint32 track_id          # Owner person track_id (0 if unassociated)
uint8 HAND_UNKNOWN = 0
uint8 HAND_LEFT    = 1
uint8 HAND_RIGHT   = 2
uint8 handedness
float32 confidence

uint8 KEYPOINT_FORMAT_UNKNOWN      = 0
uint8 KEYPOINT_FORMAT_MEDIAPIPE_21 = 1
uint8 keypoint_format

rzv2h_human_pose_msgs/Keypoint2D[] keypoints
