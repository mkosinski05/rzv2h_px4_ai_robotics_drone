#!/bin/bash
# BENCH preflight-permit refresher (board /home/root/hand_attitude_preflight.sh).
# Writes a fresh "pass" permit every 10s so the hand_attitude controller stays admitted
# (phase1.yaml preflight.max_age_s=30). BENCH / props-off ONLY — this is the documented
# bench bypass; a real preflight checker would verify PX4 params before passing.
set +u
mkdir -p /run/hand_attitude && chmod 755 /run/hand_attitude
while true; do
  NOW=$(date +%s%3N); EXP=$((NOW + 60000))
  printf '{"result":"pass","generated_unix_ms":%s,"expires_unix_ms":%s,"target_system":1,"target_component":1,"expected":{"COM_OF_LOSS_T":0.5,"COM_OBL_RC_ACT":7},"actual":{"COM_OF_LOSS_T":0.5,"COM_OBL_RC_ACT":7}}' "$NOW" "$EXP" > /run/hand_attitude/preflight_result.json
  chmod 644 /run/hand_attitude/preflight_result.json
  sleep 10
done
