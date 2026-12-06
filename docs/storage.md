# SD Card Storage Reference

Complete file manifest for the RZ/V2H drone SD card.
Both CR8 (PX4/FreeRTOS) and CA55 (Linux/ROS 2) binaries are covered.

> **Quick-start:** Use `prepare_board.sh` at the repo root to deploy everything in one command.
> See [SETUP.md](SETUP.md) for U-Boot configuration.

---

## Partition Layout

The SD card uses a three-partition scheme:

```
┌─────────────────────────────────────────────────────────────────────┐
│  SD card (≥ 16 GB recommended)                                      │
│                                                                     │
│  p1  FAT16/FAT32  ~64 MB   Renesas boot firmware (MLO, SPL, env)   │
│                            ← DO NOT TOUCH — managed by Renesas RDK │
│                                                                     │
│  p2  ext4         ~8 GB    Yocto Linux rootfs                       │
│                            ← CR8 firmware, CA55 agent, ROS 2       │
│                            ← root=/dev/mmcblk0p2 in bootargs       │
│                            ← U-Boot: mmc 0:2                        │
│                                                                     │
│  p3  ext4         remaining  PX4 persistent data                    │
│                            ← params, config, extras, flight logs    │
│                            ← U-Boot: mmc 0:3                        │
│                            ← mounted at /drone-data (via fstab)     │
└─────────────────────────────────────────────────────────────────────┘
```

### Create p3 on a fresh Yocto image

**The Yocto image only creates p1 + p2 — `/dev/mmcblk0p3` does not exist until you add
it.** This is the most common first-deploy snag: the firmware builds fine, but the board
fails to boot once an fstab entry references the missing p3. Create p3 *before* adding the
fstab line (or seeding `/drone-data`).

**Option A — card in a USB reader on the build host (recommended):**
```bash
# requires sudo; reads end-of-p2 automatically
sudo ./prepare_board.sh --sdcard /dev/sdX partition

# Or manually:
sudo parted /dev/sdX mkpart primary ext4 <end_of_p2_MiB>MiB 100%
sudo mkfs.ext4 -L drone-data /dev/sdX3
```

**Option B — directly on the running board (card already in the RDK), over SSH.**
This is the **portable form**: it auto-detects the boot disk (works for `mmcblk0` /
`sda` / `nvme0n1`, MBR or GPT), is idempotent (safe to re-run), and mounts by LABEL so
it never depends on the device name. It also writes the fstab entry, so you can skip the
manual fstab step below.
```bash
ssh root@<RDK_IP> '
  set -e
  # 1) Detect the disk that holds the running rootfs (no hard-coded device name)
  rootpart=$(findmnt -no SOURCE /)
  disk=/dev/$(lsblk -no PKNAME "$rootpart")
  # 2) Create p3 in the free space after p2 — only if it does not exist yet
  if ! { [ -b "${disk}p3" ] || [ -b "${disk}3" ]; }; then
      echo ",,L" | sfdisk --append "$disk"     # default start=after p2, default size=rest
      partprobe "$disk"; udevadm settle 2>/dev/null || true; sync
  fi
  # 3) Resolve p3 node and format ext4 only if it has no filesystem yet
  for d in "${disk}p3" "${disk}3"; do [ -b "$d" ] && p3="$d"; done
  blkid "$p3" >/dev/null 2>&1 || mkfs.ext4 -F -L drone-data "$p3"
  # 4) Persist mount by LABEL + nofail (a missing card can never block boot)
  mkdir -p /drone-data
  grep -q " /drone-data " /etc/fstab || \
    echo "LABEL=drone-data  /drone-data  ext4  defaults,noatime,nofail,commit=5  0 2" >> /etc/fstab
  mount /drone-data
  lsblk -f "$disk"
'
```
Verify `p3` now shows `ext4` / `LABEL="drone-data"` and is mounted at `/drone-data`.

---

## Complete File Manifest

### p2 — ext4 rootfs (mmc 0:2)

#### CR8 firmware — loaded by U-Boot before Linux boots

| Path on SD (from rootfs root) | U-Boot load address | Description |
|-------------------------------|---------------------|-------------|
| `boot/cr8_data/rzv2h_px4_freertos_itcm.bin` | `0x12040000` | ITCM image (~56 KB) — first instructions executed by CR8 |
| `boot/cr8_data/rzv2h_px4_freertos_sdram.bin` | `0x41008000` | SDRAM image — PX4 + FreeRTOS main binary |
| `boot/cr8_data/asxxx_drones_itcm.bin` | — | Symlink → itcm.bin (legacy alias) |
| `boot/cr8_data/asxxx_drones_sdram.bin` | — | Symlink → sdram.bin (legacy alias) |
| `boot/Image` | `0x48080000` | Linux kernel (managed by Yocto) |
| `boot/dtb/renesas/r9a09g057h4-rdk-ver1.dtb` | `0x57f00000` | Device tree — custom variant disables SPI/GPT/UART/I2C/CANFD used by CR8 |

**Build & deploy:**
```bash
./compile.sh build             # outputs to Debug/
./prepare_board.sh cr8         # SCP to board  (SSH mode)
sudo ./prepare_board.sh --sdcard /dev/sdX cr8  # direct to card
```

#### CA55 XRCE-DDS agent

| Path on rootfs | Description |
|----------------|-------------|
| `/usr/bin/CustomXRCEAgent` | Agent binary — OpenAMP/RPMsg ↔ DDS bridge |
| `/usr/bin/xrce-agent-start` | Start wrapper — probes QGC IPs, then exec agent |
| `/home/root/agent_libs/libfastdds.so.3.6.1.0` | FastDDS 3.6.1 — our custom build (coexists with system 3.5.0) |
| `/home/root/agent_libs/libfastdds.so` | Symlink (build artefact) |
| `/home/root/agent_libs/libmicroxrcedds_agent.so.3.0.1` | Micro-XRCE-DDS agent lib |
| `/home/root/agent_libs/libmicroxrcedds_agent.so.3.0` | SONAME symlink |
| `/home/root/agent_libs/libmicroxrcedds_agent.so` | Unversioned symlink |

> **Why a separate lib dir?**
> ROS 2 Jazzy ships FastDDS 3.5.0 in `/usr/lib`. Our agent requires 3.6.1 (type-hash
> compatibility with PX4 XRCE-DDS client). Keeping our libs in `/home/root/agent_libs`
> and scoping `LD_LIBRARY_PATH` via a systemd drop-in lets both versions coexist without
> touching the system lib tree. See [FastDDS version notes](#fastdds-version-coexistence).

#### systemd service files

| Path on rootfs | Description |
|----------------|-------------|
| `/etc/systemd/system/custom_xrce_agent.service` | Main service unit (ExecStart = `/usr/bin/xrce-agent-start`) |
| `/etc/systemd/system/custom_xrce_agent.service.d/fastdds-version.conf` | Drop-in: `LD_LIBRARY_PATH=/home/root/agent_libs` |
| `/etc/systemd/system/custom_xrce_agent.service.d/restart-delay.conf` | Drop-in: `RestartSec=15` (optional, board-specific) |
| `/etc/default/custom_xrce_agent` | Env file — QGC IPs, codec, camera device, AI model path |
| `/etc/systemd/system/multi-user.target.wants/custom_xrce_agent.service` | Symlink — auto-start on boot |

**Build & deploy:**
```bash
tools/build_app.sh agent
./prepare_board.sh ca55        # SCP + systemd reload (SSH mode)
sudo ./prepare_board.sh --sdcard /dev/sdX ca55  # direct to card
```

#### ROS 2 stack

| Path on rootfs | Description |
|----------------|-------------|
| `/home/root/ros2_active_track/` | ROS 2 install tree (ActiveTrack + px4_follower + px4_msgs) |
| `/home/root/ros2_active_track/lib/active_track_detector/active_track_detector` | YOLOv8 + ByteTrack detector node |
| `/home/root/ros2_active_track/lib/active_track_selector/active_track_selector` | Target selector node |
| `/home/root/ros2_active_track/lib/px4_follower/px4_follower` | PX4 OFFBOARD follower node |
| `/home/root/ai_models/yolov8n/` | DRP-AI compiled YOLOv8n model (mera.plan + preprocess/) |
| `/usr/lib/libmera2_runtime.so` | DRP-AI TVM runtime |
| `/usr/lib/libdrp_tvm_rt.so` | DRP-AI kernel driver interface |
| `/usr/lib/libdrp_rt.so` | DRP-AI low-level runtime |

**Build & deploy:**
```bash
tools/build_app.sh ros
./prepare_board.sh ros2        # rsync to board
```

---

### p3 — ext4 drone-data (mmc 0:3, mounted at /drone-data)

> U-Boot reads these files **before** Linux boots. Paths here are relative to the
> **partition root**, not the Linux mount point. The mount point `/drone-data` is
> irrelevant to U-Boot — only the partition number and relative path matter.

| U-Boot path (relative to p3 root) | Linux mount path | U-Boot load address | Description |
|------------------------------------|-----------------|---------------------|-------------|
| `cr8_data/params` | `/drone-data/cr8_data/params` | `0x41710008` (size at `0x41710000`) | Saved PX4 BSON parameters — overrides factory defaults |
| `cr8_data/etc/config.txt` | `/drone-data/cr8_data/etc/config.txt` | `0x41720008` (size at `0x41720000`) | PX4 parameter overrides (`param set NAME VALUE`) |
| `cr8_data/etc/extras.txt` | `/drone-data/cr8_data/etc/extras.txt` | `0x41730008` (size at `0x41730000`) | Extra PX4 startup commands (optional modules, arm commands) |
| `cr8_data/log/` | `/drone-data/cr8_data/log/` | — | PX4 flight logs (`.ulg`) written at runtime |

**Important:** all three data files are optional. U-Boot checks each with `if ext4load ...`
and writes a zero size word when the file is missing — PX4 then uses built-in defaults.

**Seed the structure:**
```bash
./prepare_board.sh cr8         # also seeds config.txt + extras.txt stubs via SSH
```

---

## U-Boot Address Map

```
Address       Size word    Content
─────────────────────────────────────────────────────────────
0x12040000    —            CR8 ITCM firmware (Instruction Tightly Coupled Memory)
0x41008000    —            CR8 SDRAM firmware (main PX4+FreeRTOS image)
0x41700000    size         (reserved — unused slot in current boot script)
0x41710000    size → 0x41710008   PX4 params BSON blob
0x41720000    size → 0x41720008   config.txt text
0x41730000    size → 0x41730008   extras.txt text
0x48080000    —            Linux kernel Image
0x57f00000    —            Flattened Device Tree (.dtb)
```

---

## FastDDS Version Coexistence

| Library | Version | Location | Used by |
|---------|---------|----------|---------|
| `libfastdds.so.3.5.0.0` | 3.5.0 | `/usr/lib/` (Yocto rootfs) | ROS 2 Jazzy system daemons |
| `libfastdds.so.3.6.1.0` | 3.6.1 | `/home/root/agent_libs/` | CustomXRCEAgent only |

The systemd drop-in `/etc/systemd/system/custom_xrce_agent.service.d/fastdds-version.conf`
sets `LD_LIBRARY_PATH=/home/root/agent_libs` for the agent process only. All other
processes continue to use the system 3.5.0.

**Why 3.6.1?** PX4's XRCE-DDS client generates type-hash identifiers that are only
compatible with the FastDDS version it was compiled against. Mismatched versions cause
silent topic-match failures even when the DDS session appears connected.

**Verify at runtime:**
```bash
pid=$(pidof CustomXRCEAgent)
grep libfastdds /proc/$pid/maps   # should show 3.6.1.0, not 3.5.0.0
```

---

## Deployment Commands Reference

### Full first-time setup (SSH — board running)

```bash
# 1. Build everything
./compile.sh build
tools/build_app.sh agent
tools/build_app.sh ros     # optional

# 2. Deploy everything
./prepare_board.sh all         # uses $RDK_IP or 192.168.1.150

# 3. Reboot the board
ssh root@192.168.1.150 reboot
```

### Full first-time setup (SD card in USB reader — no SSH needed)

```bash
# 1. Flash Yocto image to SD card first (using dd, bmaptool, or Renesas Flash Writer)
#    This creates p1 + p2 (Renesas Yocto rootfs).

# 2. Build everything (same as above)

# 3. Partition + deploy
sudo ./prepare_board.sh --sdcard /dev/sdX all
#    → creates p3 (drone-data) if missing
#    → mounts p2 and p3, deploys all files, unmounts cleanly

# 4. Insert SD card and boot
```

### Incremental updates

```bash
# CR8 firmware only (after ./compile.sh build)
./prepare_board.sh cr8

# CA55 agent only (after build_platform_agent.sh build)
./prepare_board.sh ca55

# ROS 2 workspace only (after tools/build_app.sh ros)
./prepare_board.sh ros2
```

### Field deployment without build environment

```bash
./prepare_board.sh --pack all  # creates board_deploy.tar.gz

scp board_deploy.tar.gz root@<BOARD_IP>:/tmp/
ssh root@<BOARD_IP> 'cd /tmp && tar xzf board_deploy.tar.gz && bash board_deploy/install.sh'
```

### Check what's deployed

```bash
./prepare_board.sh check                         # shows both host artifacts and board state
./prepare_board.sh --sdcard /dev/sdX check       # inspects card partition table
```

---

## fstab — p3 automount

> **Prerequisite — p3 must exist first.** A fresh Yocto image has only p1 + p2.
> If you add the fstab line below before creating p3, the next boot will **fail/hang
> waiting to mount a non-existent `/dev/mmcblk0p3`**. Create p3 first — see
> [Create p3 on a fresh Yocto image](#create-p3-on-a-fresh-yocto-image). Confirm it
> exists before editing fstab:
> ```bash
> ssh root@<RDK_IP> "lsblk -f /dev/mmcblk0 ; blkid /dev/mmcblk0p3"
> # Expect a p3 line with TYPE="ext4" LABEL="drone-data"
> ```

> If you used **Option B** above, the fstab entry is already written — skip this section.

Add to `/etc/fstab` on the rootfs so p3 mounts automatically at boot. Prefer mounting by
**`LABEL`** rather than `/dev/mmcblk0p3` — it survives device-name changes across boards
and readers (`mmcblk0p3` vs `sda3` vs `nvme0n1p3`). The `nofail` option is **mandatory** —
it lets the board still boot if the card/partition is ever absent, instead of dropping
into an emergency shell:

```
LABEL=drone-data  /drone-data  ext4  defaults,noatime,nofail,commit=5  0  2
```

Or create the directory and mount manually (no boot dependency):
```bash
mkdir -p /drone-data
mount -L drone-data /drone-data
```

---

## Related

- [SETUP.md](SETUP.md) — U-Boot environment setup commands (paste into U-Boot prompt)
- [HARDWARE.md](HARDWARE.md) — GPIO pinout, peripheral wiring, BOM
- [debugging.md](debugging.md) — SEGGER RTT, GDB, flight log extraction
- [../prepare_board.sh](../prepare_board.sh) — automated deploy script (source of truth for file paths)
