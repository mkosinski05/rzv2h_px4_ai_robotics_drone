# Safety & Failsafe Contract — rzv2h-platform

> **Rule:** This is a safety contract, not a guideline. Any change to a state machine,
> timeout value, or ownership rule must update this file BEFORE the code is merged.
> Violating this contract may result in loss of vehicle control in the field.

---

## 1. Ownership Map

| Decision | Owner | Must NOT be done by |
|----------|-------|---------------------|
| Arm drone | Operator (RC / QGC) or `rcS` (bench only) | CA55 node, gesture command |
| Disarm drone | PX4 internal failsafe or Operator | CA55 node directly |
| Switch to OFFBOARD mode | `rzv2h_follow_px4` / `rzv2h_gesture_ctrl_px4` (Operator triggers initial mode switch) | Autonomous without Operator |
| Exit OFFBOARD mode (normal) | `rzv2h_follow_px4` DISENGAGE state — intentionally stops heartbeat → PX4 failsafe fires | Direct mode command from CA55 |
| Exit OFFBOARD mode (emergency) | PX4 failsafe (heartbeat lost due to CA55 crash) | — |
| WL motor enable | CR8 app at startup | CA55 node |
| WL motor disable | CR8 watchdog timeout or `/cmd_vel` timeout | — |
| CR8 firmware reload | `compile.sh deploy-cr8` (dev only) | CA55 AI pipeline |

**Golden rule:** CA55 sends velocity commands only. The one allowed mechanism for CA55 to
cause OFFBOARD exit is the DISENGAGE state: intentionally stopping the heartbeat so PX4
failsafe fires cleanly. CA55 must never call `SET_MODE` or `VEHICLE_CMD_DO_SET_MODE` to
exit OFFBOARD directly.

---

## 2. Drone — Failsafe State Machine (`rzv2h_follow_px4`)

```
IDLE ──(enabled + armed + OFFBOARD)──→ ENGAGE
  ↑                                        │
  │                                  (ramp complete)
  │                                        ↓
  └──(disarmed / not OFFBOARD)─────  FOLLOW ←──── HOLD
                                        │              │
                                 (target lost)    (reacquired)
                                        ↓
                                      HOLD
                                        │
                             (lost > target_loss_disengage_s)
                                        ↓
                                   DISENGAGE
                                        │
                             (stop OFFBOARD heartbeat)
                                        ↓
                            PX4 failsafe fires (COM_OBL_RC_ACT)
```

### Timeout values (must stay consistent with PX4 params)

| Parameter | Default | Effect |
|-----------|---------|--------|
| `target_loss_disengage_s` | 3.0 s | HOLD → DISENGAGE |
| `engage_ramp_s` | 1.0 s | Velocity ramp from zero at engage |
| OFFBOARD heartbeat rate | 50 Hz | Must be maintained in ENGAGE / FOLLOW / HOLD |
| PX4 `COM_OF_LOSS_T` | 0.5 s | PX4 exits OFFBOARD if no heartbeat received |

**Heartbeat rule:**
- States ENGAGE, FOLLOW, HOLD: MUST publish `OffboardControlMode` at ≥10 Hz.
- State IDLE: MUST NOT publish `OffboardControlMode`. Publishing in IDLE would put PX4
  in a permanent OFFBOARD-ready state without Operator intent.
- State DISENGAGE: intentionally stops publishing. PX4 exits OFFBOARD after `COM_OF_LOSS_T`.
  This is the correct and expected mechanism — not a bug.

### On CA55 node crash (DRP-AI hang, OOM, etc.)

```
Symptom  : OFFBOARD heartbeat stops
PX4 action: exits OFFBOARD after COM_OF_LOSS_T (0.5 s)
Failsafe  : per COM_OBL_RC_ACT (typically HOLD or RTL)
CA55 duty : systemd unit must restart within ≤5 s
             KillSignal=SIGINT required (SIGKILL hangs DRP-AI driver)
```

---

## 3. Drone — Pre-flight Checklist

```bash
# MUST remove before any field flight (bench-only line):
commander arm -f    # in px4/boards/renesas/rzv/init/rcS

# Verify before takeoff:
[ ] Propellers NOT installed during indoor / bench tests
[ ] QGC connected and vehicle visible
[ ] /fmu/out/vehicle_status → arm_state and nav_state look correct
[ ] /active_track/target → track_id == 0 (no lock yet)
[ ] OFFBOARD mode NOT active
[ ] Battery > 50 %
```

---

## 4. Drone — Command Limits (safety bounds)

| Axis | Limit | Defined in |
|------|-------|-----------|
| Forward velocity | ±1.0 m/s | `px4_follower.yaml: forward.v_max` |
| Yaw rate | ±0.5 rad/s | `px4_follower.yaml: yaw.rate_max_rad` |
| Vertical velocity | ±0.5 m/s | `px4_follower.yaml: vertical.v_max` |

`rzv2h_follow_core` must clamp before returning `FollowCommand`.
Backends must not send commands exceeding these limits.

---

## 5. WL Robot — Failsafe

### `/cmd_vel` timeout

Currently documented / observed path (WL source is still evolving):

```
CA55 publishes /cmd_vel
  → OpenAMP/RPMsg transport
  → CR8 HilBridge ring buffer + FreeRTOS queue (AiCommandPacket)
  → motor control loop
If /cmd_vel not received within 500 ms → CR8 app publishes zero velocity automatically
If the transport stalls (RPMsg timeout) → CR8 watchdog task stops motors after 1 s
```

> Future allowed state, not current: WL may switch to a uXRCE-DDS client (on
> ch1) or a micro-ROS rclc node on CR8 — see
> [cr8_runtime_options.md](cr8_runtime_options.md). The transport remains
> OpenAMP/RPMsg in either case; only the adapter at the CA55↔CR8 boundary
> changes.

### HIL / Real-Hardware safety bullets

- **Motor watchdog stays on CR8.** Dedicated FreeRTOS task; does not depend on
  CA55 or on the transport_adapter being healthy. See §5 below for the task
  shape.
- **Host analyzer / tap is out-of-loop.** Read-only mirror of motor commands
  over UART/Ethernet for capture and analysis. The realtime control loop must
  close inside CR8 with the tap disconnected.
- **HIL sensor simulator must match the same logical contract as the real
  sensor provider.** Same units, frame conventions, sample rate, and message
  schema. Mismatches turn HIL into a misleading test.

### CR8 watchdog

```c
// In CR8 ControlTask:
if (xTaskGetTickCount() - last_cmd_tick > pdMS_TO_TICKS(1000)) {
    // Zero all motor commands
    // Log warning via RPMsg logger
}
```

The watchdog must run as a dedicated FreeRTOS task, not inline in the control loop.

### Command limits (WL)

| Axis | Limit | Defined in |
|------|-------|-----------|
| `linear.x` | ±0.5 m/s | `wl_follower.yaml: v_max` |
| `angular.z` | ±1.2 rad/s | `wl_follower.yaml: yaw_rate_max` |

---

## 6. CA55 Load Spike Behavior

When CA55 CPU spikes (AI inference overload, GStreamer encoding):

| Component | Expected behavior |
|-----------|------------------|
| DRP-AI inference | Drop frames; do not block ROS callbacks |
| ROS2 executor | `SCHED_FIFO`: follower node has higher priority than detector node |
| Follower node | If `/active_track/target` is stale for >500 ms → treat as LOST |
| Agent AI thread | `TVM_NUM_THREADS=1` to reduce CPU contention |

**Rules:**
- Inference node pinned to CPU2 (`sched_setaffinity`)
- Follower node pinned to CPU1
- Logger consumer on CPU0
- Inference and follower nodes must not share the same CPU core

---

## 7. RPMsg Stall Behavior

When an RPMsg channel stalls (CR8 not responding):

| Layer | Expected behavior |
|-------|------------------|
| CR8 RPC client | Timeout after 5 s, return `ETIMEDOUT` |
| PX4 logger | Stalls waiting for `open()` — symptom: no new `.ulog` files |
| CA55 RPC server | Blocks up to 5 s, logs error, continues |
| XRCE-DDS | Topics go stale → follower treats as LOST after timeout |

No automatic circuit breaker exists yet. If RPMsg stalls:
1. CA55 logs error
2. Operator reboots board
3. TODO: implement RPMsg health watchdog task on CR8

---

## 8. Emergency Procedures

### Drone — loss of control

```bash
1. RC switch → MANUAL / STABILIZED  (overrides OFFBOARD immediately)
2. Land manually
3. ssh root@<board> "systemctl stop custom_xrce_agent"
4. journalctl -u custom_xrce_agent -n 100
```

### WL robot — not stopping

```bash
1. Power off (no RC override available)
2. ros2 topic echo /cmd_vel       # check what CA55 is publishing
3. JLink RTT                      # check CR8 watchdog state
```

### CR8 firmware hung

```bash
ssh root@<board> "systemctl restart custom_xrce_agent"
# Agent sends reboot RPC → CR8 soft reset
# If that fails: power cycle the board
```

---

## 9. Banned Patterns

The following patterns are forbidden in platform code:

```cpp
// FORBIDDEN: CA55 sends arm command without explicit Operator intent upstream
vehicle_command.command = VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
// (Only allowed in gesture_controller with strict guard conditions)

// FORBIDDEN: two nodes publishing to the same /fmu/in/* topic simultaneously
// (Exactly one node may publish each command type at any time)

// FORBIDDEN: publishing OffboardControlMode from IDLE state
// (IDLE must NOT publish heartbeat — only ENGAGE/FOLLOW/HOLD may)
// FORBIDDEN: dropping heartbeat unexpectedly from ENGAGE/FOLLOW/HOLD
// (only DISENGAGE state may stop the heartbeat — intentionally)

// FORBIDDEN: leaving "commander arm -f" in rcS for a field flight build
```
