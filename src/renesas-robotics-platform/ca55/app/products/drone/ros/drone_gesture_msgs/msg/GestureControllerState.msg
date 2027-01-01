# Telemetry from gesture_controller — published at low rate for QGC / debug.

std_msgs/Header header

uint8 STATE_DISABLED   = 0   # Service not enabled
uint8 STATE_IDLE       = 1   # Enabled, awaiting LOCK_ME gesture
uint8 STATE_LOCKED     = 2   # Target locked, awaiting flight gesture
uint8 STATE_EXECUTING  = 3   # Translating gesture into setpoint
uint8 STATE_HOLD       = 4   # Lost gesture/target, holding position (grace)
uint8 STATE_DISENGAGE  = 5   # Lost too long, releasing OFFBOARD

uint8 state
uint32 locked_track_id        # 0 if none

uint8 last_gesture            # Last applied gesture from GestureCommand
float32 last_gesture_age_s    # Seconds since last GestureCommand

# Last commanded velocity (NED body frame), informational.
float32 cmd_vx_body_mps
float32 cmd_vy_body_mps
float32 cmd_vz_body_mps
float32 cmd_yaw_rate_rps
