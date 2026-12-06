#!/bin/sh
# demo-arbiter.sh — enforce exactly ONE setpoint-publisher stack for the selected demo.
#
# Triggered by demo-arbiter.path whenever /run/rzv2h/demo_mode changes (written by qgc_track_bridge
# from the DMOD demo_mode that custom-QGC selects over the control port). The three demos are
# mutually exclusive on the PX4 /fmu/in/* setpoint topics — the hand-attitude graph guard HARD_FAILs
# if two publishers coexist — so we STOP the others (blocking, no overlap) BEFORE we --no-block START
# the target stack.
#
#   normal        RC/manual only     → no ROS setpoint publisher
#   hand_tilt     hand-gesture demo  → hand_attitude
#   active_track  person-follow demo → active-track + px4-follower (+ auto-engage supervisor)
#
# custom_xrce_agent + qgc_track_bridge are always-on (not touched here). --no-block on start avoids
# blocking on active-track's ~10 s ExecStartPre; the convergence loop re-reads the file so a demo
# change that lands WHILE we are mid-apply is not lost (the .path trigger can be missed while the
# oneshot is busy). Conflicts= on the follower units is the systemd-level belt-and-suspenders.
set -u

STATE=/run/rzv2h/demo_mode
HAND="hand_attitude.service"
TRACK="active-track.service px4-follower.service px4-follower-enable.service"

log() { logger -t demo-arbiter "$*" 2>/dev/null; echo "demo-arbiter: $*"; }

# reset-failed after a stop so an SIGINT non-zero exit shows as clean "inactive" (not "failed"),
# and a stale failed state can never interfere with a later start / Conflicts transaction.
apply() {
  case "$1" in
    hand_tilt)
      log "demo=hand_tilt → stop person-follow stack, start hand_attitude"
      systemctl stop $TRACK; systemctl reset-failed $TRACK 2>/dev/null
      systemctl reset-failed $HAND 2>/dev/null; systemctl --no-block start $HAND
      ;;
    active_track)
      log "demo=active_track → stop hand_attitude, start person-follow stack"
      systemctl stop $HAND; systemctl reset-failed $HAND 2>/dev/null
      systemctl reset-failed $TRACK 2>/dev/null; systemctl --no-block start $TRACK
      ;;
    normal)
      log "demo=normal → stop all setpoint-publisher stacks (RC/manual only)"
      systemctl stop $HAND $TRACK; systemctl reset-failed $HAND $TRACK 2>/dev/null
      ;;
    *)
      log "demo='$1' unknown → fail-safe: stop all setpoint-publisher stacks"
      systemctl stop $HAND $TRACK; systemctl reset-failed $HAND $TRACK 2>/dev/null
      ;;
  esac
}

# Converge to the newest selection: re-read after each apply so a change that arrived while we were
# mid-apply (and thus missed the .path re-trigger) is still honoured. Bounded against a flapping file.
prev=""
i=0
while [ "$i" -lt 6 ]; do
  MODE="$(tr -d '[:space:]' < "$STATE" 2>/dev/null)"
  [ "$MODE" = "$prev" ] && break
  apply "$MODE"
  prev="$MODE"
  i=$((i + 1))
done
