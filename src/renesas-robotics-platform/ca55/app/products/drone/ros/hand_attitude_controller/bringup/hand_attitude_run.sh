#!/bin/bash
# hand_attitude controller launcher for systemd (board /home/root/hand_attitude_run.sh).
# Runs the OFFBOARD hand-attitude controller. It stays in DISABLED (heartbeat + level
# setpoint, thrust 0) until armed+offboard, then ENGAGES (hand roll -> attitude).
# Thrust override via HAND_THRUST env (default 0.10 — gentle, props-off bench).
set +u
export RCUTILS_LOGGING_BUFFERED_STREAM=0 RCUTILS_COLORIZED_OUTPUT=0
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash 2>/dev/null
source /home/root/ros2_active_track/setup.bash 2>/dev/null
source /home/root/hand_ws/install/setup.bash 2>/dev/null
PY=/home/root/hand_ws/install/share/hand_attitude_controller/config/phase1.yaml
THRUST="${HAND_THRUST:-0.10}"
# stale_ms override: the agent hand pipeline yields a VALID hand only ~60% of frames
# (yolox confidence dips even on a static image). Default 150ms drops hand_ok in the gaps
# and the engage hold-timer keeps resetting. 300ms holds the last valid hand across the
# gaps so hand_ok stays continuous -> the open-palm/upright/stable engage pose can hold.
# stale_ms 150: with the drain_hand_shm retain fix + local-rx stale gate, 150ms bridges 2-3
# dropped 30Hz frames yet holds the last tilt only ~0.15s if the hand is removed.
STALE_MS="${HAND_STALE_MS:-150.0}"
# debounce: engage hold-time. Shorter (200ms) so a good detection window engages before the
# next dropout, given the ~60% raw hand rate. (Bench demo tuning; props-off.)
DEBOUNCE_MS="${HAND_DEBOUNCE_MS:-200.0}"
# engage-pose tolerance (bench, noisy live detection): wider upright window + looser
# stability so the open-palm engage can latch without a perfectly-still hand.
UPRIGHT_DEG="${HAND_UPRIGHT_DEG:-30.0}"
STABLE_STD="${HAND_STABLE_STD:-8.0}"
# tick_hz: 50Hz now that drain_hand_shm() retains the last hand frame across ticks with no new
# SHM frame (agent ~30Hz vs tick 50Hz). Pre-fix this had to be 20Hz to avoid have_hand_ dropping
# every other tick; the retain fix makes 50Hz continuous. Override via HAND_TICK_HZ if needed.
TICK_HZ="${HAND_TICK_HZ:-50.0}"
# hand-size gates: a far/small hand has a small crop box + short roll vector. Defaults
# (min_crop_px=100, min_vec_px=30) reject it → roll.valid=false → control drops out near the
# threshold. Lower them so a smaller/farther hand still yields a valid roll (the EMA + deadband
# + rate-limit absorb the extra landmark noise). Raise back for close-range-only operation.
# MUST be integers — quality.min_crop_px/min_vec_px are declared declare_parameter<int> (read via
# as_int()). Passing a double override (e.g. 50.0) throws InvalidParameterTypeException → the node
# aborts on startup and systemd crash-loops it (was NRestarts=38, never publishing the bench permit).
MIN_CROP_PX="${HAND_MIN_CROP_PX:-50}"
MIN_VEC_PX="${HAND_MIN_VEC_PX:-15}"
# Roll responsiveness + sensitivity (props-off bench).
# deadband_deg: roll within this of neutral is zeroed. yaml default 3° means small hand tilts do
# NOTHING → the drone only reacts to a large tilt (feels unresponsive). 1° lets gentle tilts mirror
# through while still killing rest-jitter. rate_limit_dps: max slew (yaml 30°/s = ~1 s for a full
# ±15° swing → laggy); 150°/s tracks a brisk twist. ema_alpha: raw-roll EMA weight; 0.3 (yaml) adds
# ~0.15 s lag, 0.6 cuts that while keeping noise rejection. All doubles → pass with a decimal.
DEADBAND_DEG="${HAND_DEADBAND_DEG:-1.0}"
RATE_LIMIT_DPS="${HAND_RATE_LIMIT_DPS:-150.0}"
EMA_ALPHA="${HAND_EMA_ALPHA:-0.6}"
exec ros2 run hand_attitude_controller hand_attitude_controller_node \
    --ros-args --params-file "$PY" -p thrust.cmd:="$THRUST" -p tick_hz:="$TICK_HZ" \
    -p stale_ms:="$STALE_MS" -p neutral.debounce_ms:="$DEBOUNCE_MS" \
    -p neutral.upright_max_deg:="$UPRIGHT_DEG" -p neutral.stable_roll_stddev_deg:="$STABLE_STD" \
    -p quality.min_crop_px:="$MIN_CROP_PX" -p quality.min_vec_px:="$MIN_VEC_PX" \
    -p roll.deadband_deg:="$DEADBAND_DEG" \
    -p roll.rate_limit_dps:="$RATE_LIMIT_DPS" -p roll.ema_alpha:="$EMA_ALPHA"
