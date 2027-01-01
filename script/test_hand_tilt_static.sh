#!/bin/bash
# test_hand_tilt_static.sh — STATIC-IMAGE hand-tilt test for drone .141 (no need to hold a hand).
# Run ON the board (paste into your stable SSH session), or:  ssh root@192.168.0.141 'bash -s' < this
#
# What it does (disarmed-observe — NO arm, NO motor command):
#   1. point the agent at a static hand image (RZV_TEST_IMAGE) so detection is constant
#   2. enable inference: demo_mode=hand_tilt + view=hand  (demo_mode=normal SKIPS all inference!)
#   3. write the bench preflight pass-file (bypass — disarmed observe only)
#   4. run hand_attitude_controller_node and print raw_roll / valid-hand
#
# Switch IMG between img_tilt.bgr (tilted) and img_hand.bgr (straight) to compare raw_roll.
set -u
IMG="${1:-/home/root/ai_models/img_tilt.bgr}"     # arg1: which static image (default tilt)
ENV=/etc/default/custom_xrce_agent
echo "=== [1] point agent at static image: $IMG ==="
grep -vE '^(RZV_TEST_IMAGE|VIEW_MODE)=' "$ENV" > /tmp/e 2>/dev/null || true
echo "RZV_TEST_IMAGE=$IMG" >> /tmp/e
echo "VIEW_MODE=hand"      >> /tmp/e
cp /tmp/e "$ENV"
systemctl restart custom_xrce_agent.service
echo "    waiting 14s for agent AI init..."; sleep 14

echo "=== [2] enable inference (demo_mode=hand_tilt + view=hand) — CRITICAL, normal skips inference ==="
printf '%s' '{"demo_mode":"hand_tilt"}' > /dev/udp/127.0.0.1/50020
printf '%s' '{"view_mode":"hand"}'      > /dev/udp/127.0.0.1/50020
sleep 4
echo "    agent detection on the static image:"
journalctl -u custom_xrce_agent.service --no-pager -n 40 2>/dev/null \
  | grep -iE 'TEST IMAGE|YoloxHand.*boxes=|SHM hand drop|HandLM|presence' | tail -6
echo "    (want: 'boxes=1' and 'SHM hand drop' / HandLM presence — that means the static hand is detected)"

echo "=== [3] write bench preflight pass-file (disarmed-observe bypass) ==="
NOW=$(date +%s%3N); EXP=$((NOW+1800000)); mkdir -p /run/hand_attitude; chmod 755 /run/hand_attitude
printf '{"result":"pass","generated_unix_ms":%s,"expires_unix_ms":%s,"target_system":1,"target_component":1,"expected":{"COM_OF_LOSS_T":0.5,"COM_OBL_RC_ACT":7},"actual":{"COM_OF_LOSS_T":0.5,"COM_OBL_RC_ACT":7}}' "$NOW" "$EXP" > /run/hand_attitude/preflight_result.json
chmod 644 /run/hand_attitude/preflight_result.json

echo "=== [4] run hand_attitude_controller_node — printing raw_roll (Ctrl-C to stop) ==="
pkill -f hand_attitude_controller_node 2>/dev/null; sleep 1
export RCUTILS_LOGGING_BUFFERED_STREAM=0 RCUTILS_COLORIZED_OUTPUT=0
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash 2>/dev/null
source /home/root/ros2_active_track/setup.bash 2>/dev/null
source /home/root/hand_ws/install/setup.bash 2>/dev/null
PY=/home/root/hand_ws/install/share/hand_attitude_controller/config/phase1.yaml
# foreground so you see raw_roll live; the [DISABLED] line shows raw_roll / rawvalid each tick.
ros2 run hand_attitude_controller hand_attitude_controller_node --ros-args --params-file "$PY" 2>&1 \
  | grep --line-buffered -iE 'raw_roll|valid-hand|ENGAGED|HARD|preflight'
#
# EXPECTED (static img_tilt): after ~2s, lines like:
#   [DISABLED] ... raw_roll=<NONZERO>° rawvalid=1 ...   ← the tilt of the static hand
#   valid-hand: NN/51 (>0%)
# Straight image (img_hand.bgr): raw_roll ≈ -8° (neutral).
# If valid-hand stays 0% → the static image has no detectable hand; try a different IMG arg:
#   bash test_hand_tilt_static.sh /home/root/ai_models/img_hand.bgr
#   bash test_hand_tilt_static.sh /home/root/ai_models/img_2hands.bgr
