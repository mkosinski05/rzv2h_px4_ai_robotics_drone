# SD-card runtime config — `config.txt` / `extras.txt`

Change the **sensor set, IMU/EKF count, baro type, and EKF tuning by editing two
text files on the SD card and rebooting** — no firmware rebuild or reflash.

> TL;DR: edit `/drone-data/cr8_data/etc/config.txt`, `ssh root@<board> reboot`, done.
> Templates: [`docs/config-examples/config.txt`](config-examples/config.txt) ·
> [`docs/config-examples/extras.txt`](config-examples/extras.txt).

## Boot order

The CR8 PX4 firmware runs five steps at boot ([`px4_startup_shim.cpp`](../px4/boards/renesas/rzv/src/shim/px4/px4_startup_shim.cpp)):

| Step | Source | In | Holds |
|------|--------|----|-------|
| 1 | `rc.board_defaults.cmds` | firmware | factory-default params |
| 2 | BSON | SD (`params`) | QGC-saved params (override factory) |
| 3 | **`config.txt`** | **SD** | **params + sensor driver starts — override BSON** |
| 4 | `rcS` | firmware | mandatory modules: `sensors start`, `ekf2`, `commander`, `mavlink`, controllers |
| 5 | **`extras.txt`** | **SD** | **optional extra modules — run after everything** |

U-Boot reads the two SD files and stages them into SDRAM before releasing the CR8.

## What goes where

| Want to change | File | How |
|---|---|---|
| Which IMUs run + how many | `config.txt` | `icm45686 -c 1/2/3 start` lines **and** `EKF2_MULTI_IMU` (keep equal) |
| Barometer type (ICP-20100 → BMP390) | `config.txt` | comment/uncomment the `icp201xx` / `bmp390` start line + `SYS_HAS_BARO` |
| Magnetometer on/off, indoor vs outdoor | `config.txt` | `EKF2_MAG_TYPE` (`0`=AUTO outdoor, `5`=NONE indoor) + `SYS_HAS_MAG` |
| Logging profile, OFFBOARD/arming tuning | `config.txt` | `param set …` |
| Run an extra module after boot, force-arm, one-shot calib | `extras.txt` | the module/command line |
| Mandatory module order, controllers, mavlink streams | firmware `rcS` | rebuild + reflash |

**Rule of thumb:** *params and sensor-driver starts* → `config.txt` (step 3, before the
EKF). *Things that must run after the stack is up* (force-arm, `commander calibrate`) →
`extras.txt` (step 5). Sensor starts in `extras.txt` would be too late for the EKF.

## Common tasks

**Indoor bench (stop the attitude/yaw spin):**
```
param set EKF2_MAG_TYPE 5      # NONE — the indoor mag is disturbed and drags EKF yaw
```
Set back to `0` (AUTO) for outdoor/GPS flight.

**Run 2 IMUs instead of 3** (e.g. to keep the SD card at full SDR104 — see below):
```
# config.txt
? icm45686 -s -b 0 -c 1 -R 0 start
? icm45686 -s -b 0 -c 3 -R 0 start     # drop -c 2 (its data-ready is on PA0)
param set EKF2_MULTI_IMU 2             # match the IMU count
```
After changing the IMU set, give the new IMUs a gyro offset (board still): calibrate in
QGC, or add `commander calibrate gyro` to `extras.txt` for one boot.

**Switch baro to BMP390:** uncomment `? bmp390 -I -b 7 -a 0x76 start` and set
`SYS_HAS_BARO 1` in `config.txt`. (Both baro drivers are built in; the absent one just
fails its probe with `-1`.)

## PA0 / SD-card trade-off (IMU #2)

IMU #2 (`-c 2`) data-ready is wired to pin **PA0**, which is also the SD card's 1.8 V-switch
GPIO. The board DTB chooses one:

- **PA0-free DTB** → IMU #2 works, SD runs at *high-speed 3.3 V* (~12 MB/s write / 18 MB/s read).
- **SDR104 DTB** → SD runs at *SDR104 1.8 V* (~18 / 30 MB/s), IMU #2 data-ready unavailable.

Measured impact of the slower SD on the demo is **negligible** (boot +~1 s, no runtime effect —
PX4 logging needs <1 MB/s, ROS 2/agent run from RAM). Pick by whether you want the 3rd IMU.
See `docs/HARDWARE.md`.

## Gotchas

- **Every board needs `/etc/config.txt`.** Sensor starts moved out of firmware; with no
  `config.txt` the EKF never gets IMU data. Ship the template.
- **`config.txt` wins over QGC.** A param listed here is forced every boot; QGC edits to it
  won't stick. Only list params you want pinned.
- **Removing a line doesn't revert it** — the old value was mirrored into BSON by the
  deferred save. To revert: change it in QGC, or delete `/drone-data/cr8_data/params` + reboot.
- **`EKF2_MULTI_IMU` must equal the number of `icm45686` start lines.**
