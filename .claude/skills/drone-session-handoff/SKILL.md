---
name: drone-session-handoff
description: Handoff state for the RZ/V2H drone project. Use at the start of a new session to continue the ROS 2 gesture demo, SD/partition work, and PX4 debugging on the CR8/CA55 board. Covers board access, what is done, what is open, and the safety rules.
---

# Drone session handoff (RZ/V2H, PX4 on CR8 + ROS 2 on CA55)

Read this first. It replaces the earlier session's context.

## Safety rules (always)

- **Props off** for every bench, vision, and flight-control test. Never attach propellers.
- **Never use `commander arm -f`.** It skips preflight checks. Use plain `commander arm`.
- **Disarm first** when a step is unclear: `commander disarm`, then check `listener vehicle_status` shows `arming_state: 1`.
- **Do not restart `custom_xrce_agent` casually.** A restart resets the CR8 and causes the startup beep. Warn before doing it.
- Do not commit or push unless asked. Do not delete files on the board without the user's go-ahead. Look before overwriting.

## Board access

- Board: `root@192.168.1.111` (CA55, hostname `ubuntu`). Confirm the address with `hostname -I` if SSH fails. It has changed before.
- Non-interactive SSH pattern: `ssh -o BatchMode=yes -o ConnectTimeout=5 root@192.168.1.111 "<command>"`.
- SSH only works when the sandbox is off. The project `.claude/settings.json` disables it, but **the sandbox setting is read at session start**, so this new session should be able to reach the board. If `Network is unreachable` appears, the sandbox is still on: tell the user to reload the session.
- The PX4 console (`pxh>`) is reached over the MAVLink shell or serial, not SSH. Ask the user to paste console output.
- Use `$TMPDIR` for temp files, not `/tmp`.

## Hardware and partitions (SD card, 59.5G)

- p1 `boot` (vfat, 200M): first-stage boot files.
- p2 `rootfs` (ext4, mounted at `/`): **grown to 20G** by the user with GParted. Root shows 20G, 13G free, 33% used.
- p3 `drone-data` (ext4): CR8 data partition. It was empty (64K used) when checked. Its size after the GParted move is not verified.
- `/drone-data` is a plain directory on root. Nothing is mounted there. `/boot/cr8_data` (CR8 firmware `.bin` files) is on root.
- The kernel log has no mmc or EXT4 errors since boot.

## What works

- **BNO055** magnetometer driver runs (`probe OK`, `ready in magnetometer-only mode`).
- **IMU, gyro, compass** calibrated in QGC. Barometer warning fixed with `SYS_HAS_BARO 0` set in the console.
- **Preflight** passes. `commander check` returned OK after the disk resize. `pre_flight_checks_pass: True`.
- **Arm and disarm** with plain `commander arm` / `commander disarm`. Offboard via `commander mode offboard` gives `nav_state: 14`.
- **Logging** to `/fs/microsd/log` works after the resize (sess021 wrote 638 KB). Later sessions (sess022 to sess024) showed `fsync-ack timeout` and `periodic fsync failed errno:5`. The CA55 journal this boot has no stall messages. Cause not found yet.
- **Gesture controller** enabled in dry run: `/gesture_controller/set_mode` returned `enabled (dry_run)`. The Offboard heartbeat (`/fmu/in/offboard_control_mode`) runs at about 70 Hz.
- **Services:** `active-track` is active. `px4-follower` is active and was disabled earlier. `systemctl disable px4-follower` persists across reboots. `systemctl start active-track` does not.

## Gesture demo (Demo B)

- `ros2-gesture.service`: gesture classifier. It only reports gestures for the **locked track** (`/active_track/locked_track_id`). With no lock, `/perception/gestures` stays `NONE`.
- `gesture_controller` maps **body-pose** gestures to velocity only: right arm raised climbs, right arm lowered descends, arms extended yaw, arms forward or back move. It does **not** arm, change mode, or use hand shapes.
- Hand shapes: the classifier has palm, fist, point, and thumbs-up. **There is no thumbs-down**, and no flight mapping for hand shapes.
- View modes over UDP port 50020: `person` gives pose and person lock. `hand` gives hand landmarks. `normal` **turns inference off**. Use `active_track` to keep the overlay on.
- **Stock QGC cannot click-lock.** The lock step is blocked until we find another path (for example a UDP control message on port 50022). Check the tracker source before using it.
- `/perception/poses` is **not published** on the shared-memory path. Do not check it.
- `docs/Demo/Run.md` needs fixes: step 3 checks the wrong topic and has no lock step, and lines around 121 to 123 contradict the `normal` behaviour above.

## Open items (in priority order)

1. **Get SSH working** and run the gesture-chain check. Read-only, drone disarmed:
   ```bash
   source /opt/ros/jazzy/setup.bash && source /home/root/ros2_ws/install/setup.bash
   systemctl is-active custom_xrce_agent ros2-gesture active-track px4-follower
   timeout 5 ros2 topic echo /active_track/locked_track_id --once
   timeout 5 ros2 topic echo /perception/gestures --once
   timeout 5 ros2 topic echo /gesture_controller/state --once
   timeout 6 ros2 topic hz /fmu/in/offboard_control_mode
   timeout 5 ros2 topic echo /fmu/in/trajectory_setpoint --once
   ```
   - `locked_track_id` is 0 → fix the lock path first.
   - Lock set but gesture is `NONE` → classifier or view mode problem.
   - Gesture present but no setpoint → controller disabled or heartbeat missing.
2. **Find a lock path** that works with stock QGC (tracker UDP control on port 50022, or the custom QGC).
3. **Fix `docs/Demo/Run.md`** (step 3, the lock step, the `normal` contradiction).
4. **Investigate the logger `fsync` errors.** Watch `journalctl -f -u custom_xrce_agent -u active-track` in a second window during a logging session. Compare with the PX4 console timestamps.
5. **Verify p3** size and that the CR8 data path works. Decide whether to mount p3 at `/drone-data` (fstab with `nofail`). Not needed for space now.
6. **Hand-shape demo** (thumbs up/down): needs a classifier change (split thumbs-up/down) and a `gesture_controller` mapping. Propose it as a dry-run-first change for approval. Not started.
7. Later: PID/autotune calibration under tether; remove diagnostics (`[PARAMS]` helpers, 2 s drain delay, `sleep` lines in `rcS`).

## Known unverified or wrong earlier claims

- Earlier notes said `/drone-data` is on root. That is correct for now, but p3 is the intended CR8 data partition.
- The `[PARAMS]` boot diagnostic has not been captured (early boot lines are lost when the RTT reader connects late).
- `config.txt` `SYS_HAS_BARO 0` was not confirmed as applied at boot. It was set by console.
- `bmm150`, `bmp388`, `ina228` on bus 7 fail to probe at boot.
- The 19:23 board reboot is unexplained.
