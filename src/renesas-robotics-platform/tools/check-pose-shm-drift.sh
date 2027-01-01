#!/usr/bin/env bash
# check-pose-shm-drift.sh — drift guard for the rzv2h_shm pose/hand SHM ABI.
#
# Phase C drone-preset gate: the canonical rzv2h_shm/pose_shm.hpp now lives in the
# platform (producer side, ca55/agent/ai/ai_thread.cpp depends on it):
#
#   ca55/agent/include/rzv2h_shm/pose_shm.hpp   <-- canonical (this repo)
#
# The drone consumer (gesture_classifier ROS2 package) still ships its own copy in
# the product repo until it is migrated to consume the platform copy. While both
# copies exist they MUST stay byte-identical (same SPSC struct layout, epoch
# seqlock, SHM names, queue capacity) or the producer and consumer disagree on the
# shared-memory ABI and silently corrupt pose/hand frames.
#
# Drift guard for the drone preset gate (Option B): while the drone consumer still
# has its own copy, exact-byte cmp is acceptable short-term.
#
# Usage:
#   tools/check-pose-shm-drift.sh <consumer_pose_shm.hpp>
# Exit: 0 = identical (PASS), non-zero = drift / missing file (FAIL).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CANONICAL="$SCRIPT_DIR/../ca55/agent/include/rzv2h_shm/pose_shm.hpp"

die(){ echo "[check-pose-shm-drift] ERROR: $*" >&2; exit 1; }

[ -f "$CANONICAL" ] || die "canonical header missing: $CANONICAL (platform tree corrupt)"

CONSUMER="${1:-}"
[ -n "$CONSUMER" ] || die "usage: $0 <consumer pose_shm.hpp path>"
[ -f "$CONSUMER" ] || die "consumer header not found: $CONSUMER"

if cmp -s "$CANONICAL" "$CONSUMER"; then
  echo "[check-pose-shm-drift] PASS: consumer copy byte-identical to platform canonical"
  exit 0
fi
echo "[check-pose-shm-drift] DRIFT between canonical and consumer copy:" >&2
diff -u "$CANONICAL" "$CONSUMER" >&2 || true
die "rzv2h_shm pose/hand SHM ABI drift — reconcile $CONSUMER with the platform canonical ($CANONICAL)"
