# A classified human gesture OBSERVATION (capability: human_gesture). Describes the BODY POSE
# observed — NOT a robot action. Drone-flavoured action intent (LAND/RTL/ORBIT) is NOT here; the
# observation->action mapping lives in the product controller (e.g. drone gesture_controller params).
# Replaces gesture_msgs/GestureCommand (which conflated observation with drone actions).
std_msgs/Header header
uint32 track_id

uint8 OBS_NONE=0
uint8 OBS_T_POSE=1
uint8 OBS_RIGHT_ARM_RAISED=2
uint8 OBS_RIGHT_ARM_LOWERED=3
uint8 OBS_LEFT_ARM_EXTENDED=4
uint8 OBS_RIGHT_ARM_EXTENDED=5
uint8 OBS_BOTH_ARMS_FORWARD=6
uint8 OBS_BOTH_ARMS_BACK=7
uint8 OBS_OPEN_PALM=8
uint8 OBS_FIST=9
uint8 OBS_ARMS_CROSSED_CHEST=10
uint8 OBS_HANDS_ON_HEAD=11
uint8 OBS_RIGHT_FOREARM_UP=12
uint8 OBS_RIGHT_FOREARM_DOWN=13
uint8 OBS_RIGHT_FOREARM_ACROSS_CHEST=14
uint8 OBS_RIGHT_FOREARM_OUT=15
uint8 OBS_CUSTOM=255      # escape hatch: see `label`+`vocabulary` (dexterous-hand/finger gestures)
uint8 observation

string label              # human-readable label, esp. for OBS_CUSTOM
string vocabulary         # vocabulary id this observation belongs to (e.g. "drone_v1", "hand_v1")

uint8 BODY_UNKNOWN=0
uint8 BODY_FULL=1
uint8 BODY_LEFT_ARM=2
uint8 BODY_RIGHT_ARM=3
uint8 BODY_LEFT_HAND=4
uint8 BODY_RIGHT_HAND=5
uint8 BODY_BOTH_HANDS=6
uint8 body_part

float32 confidence        # classifier confidence in [0,1]
uint32 hold_frames        # consecutive frames the observation has been held (debounce evidence)
