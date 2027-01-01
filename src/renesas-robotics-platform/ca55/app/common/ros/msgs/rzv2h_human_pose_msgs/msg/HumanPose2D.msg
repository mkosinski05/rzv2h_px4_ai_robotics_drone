# 2D human-body keypoints from a pose model. Replaces gesture_msgs/PoseKeypoints.
# keypoint_format avoids locking the ABI to COCO-17: a different
# pose model / a dexterous-hand product can declare its own layout without a new package.
std_msgs/Header header
uint32 track_id          # 0 = invalid, else stable id (from tracker if upstream)
# Person bounding box (pixels), alongside keypoints.
uint32 bbox_x
uint32 bbox_y
uint32 bbox_w
uint32 bbox_h
float32 confidence       # detection confidence [0,1]

uint8 KEYPOINT_FORMAT_UNKNOWN      = 0
uint8 KEYPOINT_FORMAT_COCO_17      = 1   # 0 nose,1/2 eyes,3/4 ears,5/6 shoulders,7/8 elbows,
                                         # 9/10 wrists,11/12 hips,13/14 knees,15/16 ankles
uint8 KEYPOINT_FORMAT_MEDIAPIPE_33 = 2
uint8 keypoint_format

# Keypoints in the order defined by keypoint_format (variable-length — not fixed [17]).
rzv2h_human_pose_msgs/Keypoint2D[] keypoints
