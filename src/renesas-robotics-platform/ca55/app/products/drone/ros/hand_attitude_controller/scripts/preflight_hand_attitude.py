#!/usr/bin/env python3
# preflight_hand_attitude.py — Phase 1 preflight live-param gate (plan D10).
#
# PX4 params are NOT bridged over uXRCE-DDS and there is no pxh/remote shell on the target,
# so we read them over the SAME MAVLink link QGC uses (SiK telemetry / UDP) with pymavlink
# PARAM_REQUEST_READ, compare against the values the controller depends on, and write a
# CA55-local result-file the node admits at startup. The node never reads params itself.
#
# Topology (D5/D6): the result-file MUST end up on a CA55-local path the node reads. If this
# script runs on the GCS, write locally then scp the file to the CA55 path (and prefer the
# node's CA55-local mtime as the freshness anchor) BEFORE launching the node.
#
# Contract written (atomic temp+rename; the previous file is removed first):
#   {
#     "script_version": "...", "result": "pass"|"fail",
#     "generated_unix_ms": ..., "expires_unix_ms": ...,
#     "mavlink_url": "...", "target_system": N, "target_component": N,
#     "expected": { "COM_OF_LOSS_T": 0.5, "COM_OBL_RC_ACT": 7, ["RC_MAP_AUX1": 9] },
#     "actual":   { "COM_OF_LOSS_T": ...,  "COM_OBL_RC_ACT": ...,  ["RC_MAP_AUX1": ...] }
#   }
#
# Exit code: 0 if result == "pass", 1 otherwise. A non-zero exit (or a missing/expired/
# wrong file) keeps the node in PREFLIGHT_FAILED (publishes NOTHING).
#
# Example:
#   ./preflight_hand_attitude.py --url udp:0.0.0.0:14550 \
#       --out /run/hand_attitude/preflight_result.json --rc-mode offboard_implicit

import argparse
import json
import os
import sys
import tempfile
import time

SCRIPT_VERSION = "pr1-1"

# Expected values the controller depends on (must match config/phase1.yaml
# px4_params_expected). COM_OF_LOSS_T is a float; the rest are integers.
EXPECTED = {
    "COM_OF_LOSS_T": 0.5,
    "COM_OBL_RC_ACT": 7,
}
EXPECTED_AUX1 = {"RC_MAP_AUX1": 9}

FLOAT_TOL = 1e-3


def read_param(master, name, timeout_s):
    """PARAM_REQUEST_READ a single param by name; return its float value or None."""
    master.mav.param_request_read_send(
        master.target_system, master.target_component, name.encode("ascii"), -1
    )
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        msg = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=timeout_s)
        if msg is None:
            continue
        pid = msg.param_id
        if isinstance(pid, bytes):
            pid = pid.decode("ascii", errors="replace")
        if pid.strip("\x00") == name:
            return float(msg.param_value)
    return None


def atomic_write(path, payload):
    """Remove any stale file, then write payload via temp-file + rename in the same dir."""
    d = os.path.dirname(os.path.abspath(path)) or "."
    os.makedirs(d, exist_ok=True)
    try:
        os.remove(path)
    except FileNotFoundError:
        pass
    fd, tmp = tempfile.mkstemp(dir=d, prefix=".preflight_", suffix=".json")
    try:
        with os.fdopen(fd, "w") as f:
            f.write(payload)
            f.flush()
            os.fsync(f.fileno())
        os.chmod(tmp, 0o644)  # owner-write only; node rejects group/world-writable
        os.replace(tmp, path)
    except Exception:
        try:
            os.remove(tmp)
        except OSError:
            pass
        raise


def main():
    ap = argparse.ArgumentParser(description="Hand-attitude Phase 1 preflight param gate")
    ap.add_argument("--url", required=True,
                    help="MAVLink endpoint, e.g. udp:0.0.0.0:14550 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=57600, help="serial baud (serial URLs only)")
    ap.add_argument("--out", required=True, help="result-file path (CA55-local for the node)")
    ap.add_argument("--target-system", type=int, default=1)
    ap.add_argument("--target-component", type=int, default=1)
    ap.add_argument("--rc-mode", choices=["aux1", "offboard_implicit"],
                    default="offboard_implicit",
                    help="aux1 also checks RC_MAP_AUX1==9")
    ap.add_argument("--max-age-s", type=float, default=30.0,
                    help="result validity window (expires = generated + this)")
    ap.add_argument("--timeout-s", type=float, default=5.0, help="per-param read timeout")
    args = ap.parse_args()

    try:
        from pymavlink import mavutil
    except ImportError:
        print("ERROR: pymavlink not installed (pip install pymavlink)", file=sys.stderr)
        return 2

    expected = dict(EXPECTED)
    if args.rc_mode == "aux1":
        expected.update(EXPECTED_AUX1)

    print(f"connecting to {args.url} …", file=sys.stderr)
    master = mavutil.mavlink_connection(args.url, baud=args.baud)
    if master.wait_heartbeat(timeout=args.timeout_s * 2) is None:
        print("ERROR: no heartbeat", file=sys.stderr)
        _write_fail(args, expected, {}, "no heartbeat")
        return 1
    # Lock onto the requested target ids (wait_heartbeat sets them from the first HB).
    master.target_system = args.target_system
    master.target_component = args.target_component

    actual = {}
    ok = True
    reasons = []
    for name in expected:
        val = read_param(master, name, args.timeout_s)
        actual[name] = val
        if val is None:
            ok = False
            reasons.append(f"{name}: no PARAM_VALUE")
            continue
        exp = expected[name]
        if isinstance(exp, float):
            match = abs(val - exp) <= FLOAT_TOL
        else:
            match = int(round(val)) == int(exp)
        if not match:
            ok = False
            reasons.append(f"{name}={val} (expected {exp})")

    now_ms = int(time.time() * 1000)
    payload = {
        "script_version": SCRIPT_VERSION,
        "result": "pass" if ok else "fail",
        "generated_unix_ms": now_ms,
        "expires_unix_ms": now_ms + int(args.max_age_s * 1000),
        "mavlink_url": args.url,
        "target_system": args.target_system,
        "target_component": args.target_component,
        "expected": expected,
        "actual": actual,
    }
    atomic_write(args.out, json.dumps(payload, indent=2))

    if ok:
        print(f"PREFLIGHT PASS → {args.out}", file=sys.stderr)
        return 0
    print("PREFLIGHT FAIL: " + "; ".join(reasons), file=sys.stderr)
    return 1


def _write_fail(args, expected, actual, reason):
    now_ms = int(time.time() * 1000)
    atomic_write(args.out, json.dumps({
        "script_version": SCRIPT_VERSION,
        "result": "fail",
        "generated_unix_ms": now_ms,
        "expires_unix_ms": now_ms + int(args.max_age_s * 1000),
        "mavlink_url": args.url,
        "target_system": args.target_system,
        "target_component": args.target_component,
        "expected": expected,
        "actual": actual,
        "reason": reason,
    }, indent=2))


if __name__ == "__main__":
    sys.exit(main())
