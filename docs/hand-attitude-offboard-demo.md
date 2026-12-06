# Hand-Attitude OFFBOARD Demo — Setup Guide

Indoor, **props-OFF, headball-bench** demo: the drone arms into OFFBOARD and a ROS 2 controller
mirrors your **hand tilt → drone roll**. A custom QGroundControl drives it over UDP/JSON.

> ⚠️ **SAFETY — props OFF only.** Mount the drone on the headball stand, keep the area clear, and
> keep the RC kill switch in hand at all times. The RC kill switch always disarms. Never run this
> with propellers attached.

---

## 1. PX4 parameters (board: `/drone-data/cr8_data/etc/config.txt`, or via QGC)

`config.txt` is the canonical user param layer (highest priority, persisted to BSON on boot).
Set params **here**, not in `extras.txt` (which is only for starting optional modules).

| Param | Value | Why |
|-------|-------|-----|
| **`COM_FORCE_OF_ARM`** | `1` | Permit RC arming **straight into OFFBOARD**, gated at runtime by a live `force_offboard` permit from QGC. Default `0` = stock PX4 arming. Bench-only. |
| **`COM_OF_NOEST`** | `1` | Allow OFFBOARD without a valid XY position/velocity estimate (indoor, no GPS). Required for **active-track** (position/velocity OFFBOARD); harmless for hand-attitude (attitude-only — not gated by the estimate check). Set `0` for outdoor GPS flight. |
| `COM_FLTMODE6` | `7` | RC flight-mode switch position 6 → OFFBOARD (pre-set in `rc.board_defaults.cmds`). |
| `COM_OBL_RC_ACT` | `7` | OFFBOARD-loss action → **Disarm** (a dead controller must abort, never coast). |
| `COM_OF_LOSS_T` | `0.5` | OFFBOARD signal-loss timeout (s) → prompt disarm. |

```sh
# Append to /drone-data/cr8_data/etc/config.txt (or set the two demo params from the QGC param panel):
param set COM_FORCE_OF_ARM 1
param set COM_OF_NOEST      1
```

Params in `config.txt` take effect on the next **cold power-cycle** (see §6).

---

## 2. CA55 systemd services (`systemctl enable --now`)

| Service | Role | Demo |
|---------|------|------|
| `custom_xrce_agent.service` | XRCE-DDS ↔ PX4 bridge + RPC + AI camera + **UDP control(50020)/telemetry(50021)** | **enabled** |
| `qgc_track_bridge.service` | Re-publishes the agent's DMOD broadcast → ROS 2 `/hand_attitude/force_offboard` + `/hand_attitude/engage_permit` (**required** — without it `force_offboard` never reaches the controller) | **enabled** |
| `hand_attitude_preflight.service` | Writes the bench preflight permit | **enabled** |
| `hand_attitude.service` | The hand-attitude OFFBOARD controller (`hand_attitude_run.sh`) | **enabled** |
| `active-track.service` | Person-follow demo — **mutually exclusive** with the hand demo | **disabled** |

```sh
systemctl enable --now custom_xrce_agent qgc_track_bridge hand_attitude_preflight hand_attitude
systemctl disable --now active-track
```

`extras.txt` keeps `commander arm -f` **commented** — there is **no auto-arm on boot**; arming is
always RC- or QGC-initiated and gated by `force_offboard`.

---

## 3. Agent env (`/etc/default/custom_xrce_agent`)

| Var | Demo value | Note |
|-----|-----------|------|
| `ENABLE_AI_CAMERA` | `1` (built with `ENABLE_AI_CAMERA=ON`) | live V4L2 + DRP-AI inference + overlay/stream |
| `XRCE_COMM_CORE` | `2` | RPMsg/OpenAMP channel index — **must be even** |
| `QGC_IP_CANDIDATES` | `<QGC host IP>` (e.g. `192.168.0.100`) | telemetry + H.26x video destination |

---

## 4. Custom QGroundControl (UDP/JSON to the agent)

QGC talks to the agent over plain UDP/JSON, separate from MAVLink:

- **Control → agent `:50020`** (one JSON object/datagram):
  - **Demo preset** (one-shot): `demo_mode` (`normal`/`hand_tilt`/`active_track`) + `view_mode`
    (`person`/`hand`) + `conf_min` + `draw_skeleton` + `box_style`.
  - **`force_offboard`** (SAFETY) — sent on toggle **and** in every ~2 Hz heartbeat
    (`{"heartbeat":true,"force_offboard":<bool>}`). `true` = permit the bench arm bypass; if the
    heartbeat goes stale **>2 s** the permit is auto-revoked (PX4 re-denies / disarms).
  - **`lock {x,y,type}`** = lock the target under a click; **`unlock`** = release (stops control).
  - `video_fps`, `video_zoom`.
- **Telemetry ← agent `:50021`** (~5 Hz): perf (`cpu_ca55`, `infer_*_ms`, fps, …) + a read-only
  echo of the current config so QGC re-syncs its UI on reconnect (`force_offboard` is **not**
  echoed — QGC owns it).

---

## 5. How it works (force_offboard chain)

```
custom-QGC ──UDP 50020 {force_offboard, heartbeat 2Hz}──▶ agent (watchdog 2s)
   └─ DMOD broadcast ──▶ qgc_track_bridge ──▶ /hand_attitude/force_offboard (fail-closed)
        └─ hand_attitude controller ──MAV_CMD_USER_1 @2Hz──▶ /fmu/in/vehicle_command
             └─ PX4 Commander gate: COM_FORCE_OF_ARM && permit fresh(<2s) && nav_state==OFFBOARD
```

Both **RC-arm** and **QGC-arm** into OFFBOARD work **only while `force_offboard` is ON**. Heartbeat
stop / toggle OFF → controller disarms. Five fail-closed layers (agent 2 s, bridge 1.5 s,
controller 1.5 s, PX4 2 s) ensure a lost link can never leave the bypass latched on.

---

## 6. Run the demo

1. **Cold power-cycle** the board (full power off → on). The CR8/PX4 firmware is U-Boot cold-loaded
   — a warm `reboot` does **not** reload it. Wait ~35 s (CR8 30 s init + agent start).
2. Confirm `/dev/rpmsg*` exist and `ros2 topic list | grep /fmu` shows ≥5 topics.
3. In QGC: pick the **Hand-Gesture** demo preset, then toggle **force_offboard ON**.
4. **Lock a hand** (click it in QGC).
5. **Arm** into OFFBOARD: RC flight-mode switch → Offboard + RC arm, **or** the QGC arm button.
6. **Tilt your hand** → the drone rolls to match.
7. Toggle force_offboard OFF (or stop QGC) → auto-disarm.

---

## 7. Tuning (`/home/root/hand_attitude_run.sh` env overrides)

| Env | Default | Effect |
|-----|---------|--------|
| `HAND_THRUST` | `0.10` | engaged motor thrust 0–0.5 (gentle so the differential is audible) |
| `HAND_DEADBAND_DEG` | `1` | roll deadband around neutral — smaller = small tilts register |
| `HAND_RATE_LIMIT_DPS` | `150` | max roll-command slew — higher = snappier tracking |
| `HAND_EMA_ALPHA` | `0.6` | raw-roll smoothing — higher = less lag, more noise |
| `HAND_MIN_CROP_PX` / `HAND_MIN_VEC_PX` | `50` / `15` | min hand size for a valid roll — lower = farther/smaller hand works |

Set in `hand_attitude.service` (`Environment=…`) or export before `hand_attitude_run.sh`.

---

## 8. Standalone test (no QGC)

`/home/root/demo_hand_live.sh [thrust]` runs the controller directly and emits the demo preset +
a `force_offboard` heartbeat itself (so RC-arm works without QGC). Ctrl-C stops it → heartbeat dies
→ PX4 disarms.

---

## Troubleshooting

| Symptom | Cause / fix |
|---------|-------------|
| `Arming denied: switch to manual mode first` in OFFBOARD | `force_offboard` not reaching PX4 — check `qgc_track_bridge.service` running, QGC toggle ON + heartbeats arriving, `COM_FORCE_OF_ARM=1`. |
| QGC `Arm/Disarm command temporarily rejected` | An arming/preflight check failed — check the preflight permit + estimate (`COM_OF_NOEST`). |
| No `/fmu/*` topics after boot | CR8 not loaded — **cold** power-cycle (not warm `reboot`); wait 30 s; check `/dev/rpmsg*`. |
| Motors don't spin after arming OFFBOARD | No hand locked → controller in HOLD (thrust 0). Lock a hand. |
| Small hand tilt → no motor change | Lower `HAND_DEADBAND_DEG`; raise `HAND_RATE_LIMIT_DPS` / `HAND_THRUST`. |
| ina228 / PM03D power telemetry missing | Cold power-cycle resets the PM03D / I2C bus (warm reboot doesn't). Confirm battery through PM03D. |
