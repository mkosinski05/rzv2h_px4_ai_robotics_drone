# Development Environment Setup

Quick guide to set up and deploy firmware on Renesas RZ/V2H. For hardware pinout/wiring, see [HARDWARE.md](HARDWARE.md).

> **Tuning sensors / EKF without a rebuild:** the sensor set (mag / IMU / baro), IMU & EKF
> count, mag mode, and logging/arming params live on the SD card in `config.txt` /
> `extras.txt` — edit and reboot, no reflash. See **[SD_CONFIG.md](SD_CONFIG.md)**. A new SD
> card needs `config.txt` from [`config-examples/`](config-examples/) or the EKF gets no sensors.

---

## Quick Start

### 1. Prerequisites

- **Host PC**: x86_64 Linux (Ubuntu 20.04+ recommended)
- **Target Board**: Renesas RZ/V2H RDK with SD card flashed
- **ARM GNU Toolchain 13.3**: [Download](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads)
  - Install to `/opt/toolchains/gcc_arm/13_3-Rel1`
  - Set `export TOOLCHAIN_BASE_PATH="/opt/toolchains/gcc_arm/13_3-Rel1"`
- **Build tools**: `sudo apt-get install -y build-essential git cmake ninja-build`
- **Python**: `compile.sh` auto-installs the packages it needs (kconfiglib, empy, pyyaml, ...) into
  `--user` site-packages on first run. On Debian/Ubuntu with Python >= 3.11 this hits PEP 668
  (`error: externally-managed-environment`); `compile.sh` detects that and retries with
  `--break-system-packages` automatically — no action needed. To install manually instead:
  `pip3 install --user --break-system-packages empy==3.3.4 pyyaml kconfiglib pyros-genmsg pyros-genpy jinja2 jsonschema lxml`
- **Optional**: SEGGER J-Link for debugging

### 2. Clone & Build

```bash
git clone https://github.com/Renesas-SST/rzv2h_px4_freertos.git
cd rzv2h_px4_freertos
git submodule update --init --recursive

export TOOLCHAIN_BASE_PATH="/opt/toolchains/gcc_arm/13_3-Rel1"
./compile.sh build
# ./compile.sh also builds the CA55 agent afterward (via tools/build_app.sh agent),
# unless RZV_SKIP_CA55_AGENT=ON. To build only the agent: ./tools/build_app.sh agent
```

**Outputs:**
- `Debug/rzv2h_px4_freertos_itcm.bin`, `Debug/rzv2h_px4_freertos_sdram.bin` — CR8 firmware
- `board/ca55/agent/build_platform/CustomXRCEAgent` — CA55 agent

### 3. Configure RDK: DTB + U-Boot

**Step 1: Copy custom DTB to RDK**

Disables peripherals controlled by CR8 (SPI, GPT/PWM, UART, I2C, CANFD):

```bash
scp r9a09g057h4-rdk-ver1-disabled-spi-gpt-serial-i2c-canfd.dtb \
  root@<RDK_IP>:/boot/dtb/renesas/r9a09g057h4-rdk-ver1.dtb
```

**Step 2: Configure U-Boot (at RDK U-Boot prompt)**

Set bootargs:
- Add `mmc rescan` + retry to improve cold-boot stability after power unplug/replug.
- Load kernel/DTB via `kernel_addr_r` and `fdt_addr_r` to avoid overlap and unstable relocation behavior.
- Fail fast if `run px4` fails, so Linux is not booted with CR8 firmware load errors.
- **CR8 boot handshake (Tier 1):** CR8 firmware writes `0xDEADBEEF` to `0x41500000` once its basic
  init is done (`src/runtime/main_task_entry.c`). `bootcmd` zeroes that word **before** releasing CR8
  (the flag survives a warm reset — stale-positive otherwise), then `run cr8wait` polls it (20 × 250 ms,
  ~5 s timeout, dcache off while polling) before booting Linux. Console prints `cr8_ready` or
  `cr8_handshake_timeout` every boot — use it to tell "CR8 came up" apart from "CR8 dead" on a bad boot.
  The old fixed `sleep 3` is kept after the poll as a conservative floor; trim it only after cold-boot
  stability is confirmed.
- `panic=1` — the yocto 6.10 kernel has `CONFIG_PROVE_LOCKING=y` (lockdep debug feature) that causes a deterministic NULL-ptr panic in `mm_core_init` on cold power-on due to uninitialized DRAM state. With `panic=1` the kernel auto-reboots 1 s after any panic, self-healing in ≤3 boot cycles. Root fix: rebuild kernel with `CONFIG_PROVE_LOCKING=n` (see Troubleshooting).
- `usbcore.autosuspend=-1` — disables USB auto-suspend globally, preventing mid-flight USB camera disconnects.
```bash
setenv bootargs 'rw rootwait earlycon root=/dev/mmcblk0p2 clk-ignore-unused panic=1 usbcore.autosuspend=-1'
setenv bootdelay 1
setenv bootm_size 0x20000000
setenv kernel_addr_r 0x48080000
setenv fdt_addr_r 0x57f00000
setenv fdt_high 0xffffffffffffffff
setenv initrd_high 0xffffffffffffffff
setenv sd0load 'mmc dev 0; mmc rescan; ext4load mmc 0:2 ${ocaaddr} boot/${ocabin}; ext4load mmc 0:2 ${codaddr} boot/${codbin}; ext4load mmc 0:2 ${kernel_addr_r} boot/Image; ext4load mmc 0:2 ${fdt_addr_r} boot/dtb/renesas/r9a09g057h4-rdk-ver1.dtb; run prodsd0bootargs'
setenv bootcmd_check 'run sd0load'
setenv bootimage 'booti ${kernel_addr_r} - ${fdt_addr_r}'
setenv cr8wait 'dcache off; setenv cr8ok 0; for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do if test ${cr8ok} = 0; then if itest.l *41500000 == deadbeef; then setenv cr8ok 1; echo cr8_ready; else sleep 0.25; fi; fi; done; dcache on; if test ${cr8ok} = 0; then echo cr8_handshake_timeout; md.l 0x41500000 1; fi'
setenv bootcmd 'mw.l 0x41500000 0x00000000; if run bootcmd_check; then echo sd0load_ok; else echo sd0load_retry; sleep 1; if run bootcmd_check; then echo sd0load_ok_retry; else echo sd0load_failed; reset; fi; fi; if run px4; then run cr8wait; sleep 3; dcache flush; run bootimage; else echo px4_load_failed; reset; fi'
saveenv
```

Define `px4` command (copy-paste as single command):
```bash
setenv px4 'dcache off; \
mw.l 0x10420D24 0x04000000; \
mw.l 0x10420600 0xE000E000; \
mw.l 0x10420604 0x00030003; \
mw.l 0x10420908 0x1FFF0000; \
mw.l 0x10420C44 0x003F0000; \
mw.l 0x10420C14 0x00000000; \
mw.l 0x10420908 0x10001000; \
mw.l 0x10420C48 0x00000020; \
mw.l 0x10420908 0x1FFF1FFF; \
mw.l 0x10420C48 0x00000000; \
ext4load mmc 0:2 0x12040000 boot/cr8_data/rzv2h_px4_freertos_itcm.bin; \
ext4load mmc 0:2 0x41008000 boot/cr8_data/rzv2h_px4_freertos_sdram.bin; \
mw.l 0x41700000 0x00000000; \
mw.l 0x41710000 0x00000000; \
if ext4load mmc 0:3 0x41710008 cr8_data/params; then mw.l 0x41710000 ${filesize}; fi; \
mw.l 0x41720000 0x00000000; \
if ext4load mmc 0:3 0x41720008 cr8_data/etc/config.txt; then mw.l 0x41720000 ${filesize}; fi; \
mw.l 0x41730000 0x00000000; \
if ext4load mmc 0:3 0x41730008 cr8_data/etc/extras.txt; then mw.l 0x41730000 ${filesize}; fi; \
mw.l 0x10420C14 0x00000003; \
dcache on;'
```

Save and reboot:
```bash
saveenv
reset
```

#### Optional — dedicate CPU2 to inference (`isolcpus`)

The systemd `CPUAffinity=` directives shipped with `prepare_board.sh ca55` already
keep inference on CPU2, the DDS bridge on CPU3, and the follower on CPU1, with
CPU0/CPU1 left as a shared pool for other ROS 2 work. That is sufficient for most
cases. Only consider strict isolation if `mpstat -P ALL 1 10` after deploy still
shows non-trivial kernel work (`kworker/2:*`, IRQs) landing on CPU2 AND inference
jitter measurements remain unacceptable.

First verify kernel support on the running board:
```bash
ssh root@<RDK_IP> 'zcat /proc/config.gz | grep -E "NO_HZ_FULL|RCU_NOCB_CPU"'
# Expect: CONFIG_NO_HZ_FULL=y and CONFIG_RCU_NOCB_CPU=y
```

If both are present, append the isolation flags to the existing `bootargs`:
```bash
# At U-Boot prompt
setenv bootargs 'rw rootwait earlycon root=/dev/mmcblk0p2 clk-ignore-unused panic=1 usbcore.autosuspend=-1 isolcpus=2 nohz_full=2 rcu_nocbs=2'
saveenv
reset
```

Effect: the scheduler will not place any task on CPU2 unless its affinity
explicitly allows it (which the `active-track.service` cpuset does), the
periodic scheduler tick is suppressed on CPU2, and RCU callbacks are routed to
other cores. Trade-off: any ROS 2 node you start without affinity will avoid
CPU2 entirely — leaving it idle if inference is not active.

### 4. Deploy Firmware

> **First-time only — create p3 (`/drone-data`) before this step.** A fresh Yocto image
> has only p1 (boot) + p2 (rootfs); `/dev/mmcblk0p3` does **not** exist yet. If you seed
> `/drone-data` and add the fstab automount (below) without creating p3 first, the next
> boot fails trying to mount the missing partition. See
> [storage.md → Create p3 on a fresh Yocto image](storage.md#create-p3-on-a-fresh-yocto-image),
> or quickly on the running board:
> ```bash
> ssh root@<RDK_IP> "lsblk -f /dev/mmcblk0"   # is there a p3?
> # if not, create it (see storage.md Option B), then continue
> ```

```bash
# Create directories on RDK (first-time only)
ssh root@<RDK_IP> "mkdir -p /boot/cr8_data /drone-data/cr8_data/etc"

# Deploy CR8 firmware binaries to SD p2
scp Debug/rzv2h_px4_freertos_itcm.bin root@<RDK_IP>:/boot/cr8_data/
scp Debug/rzv2h_px4_freertos_sdram.bin root@<RDK_IP>:/boot/cr8_data/

# Deploy CA55 agent (if built)
scp board/ca55/agent/build_platform/CustomXRCEAgent root@<RDK_IP>:/usr/bin/
```

**Reboot** — board will now auto-start CR8 PX4 and CA55 Linux.

---

## Storage Layout

CR8 data split across SD partitions:

| Location | SD partition | Content | Updated |
|----------|-------------|---------|---------|
| `/boot/cr8_data/` | p2 (rootfs) | Firmware binaries | On rebuild |
| `/drone-data/cr8_data/` | p3 | Params, config, logs | QGC/flight |

**U-Boot partition refs:**
- `mmc 0:2` = SD p2 → firmware at `boot/cr8_data/`
- `mmc 0:3` = SD p3 → params/config/extras at `cr8_data/`

**Automount p3 at `/drone-data` (first-time only):** the portable create-p3 snippet in
[storage.md → Option B](storage.md#create-p3-on-a-fresh-yocto-image) already writes this
entry — only do this manually if you created p3 some other way. Mount by `LABEL` (not the
device path) so it survives device-name changes; `nofail` is required so a missing card
never blocks boot:
```bash
ssh root@<RDK_IP> "grep -q ' /drone-data ' /etc/fstab || \
  echo 'LABEL=drone-data  /drone-data  ext4  defaults,noatime,nofail,commit=5  0  2' >> /etc/fstab"
ssh root@<RDK_IP> "mount /drone-data"   # verify it mounts now (no reboot needed)
```

---

## Customize Boot Without Rebuilding

### Override params (config.txt)

Create on RDK:
```bash
ssh root@<RDK_IP> "mkdir -p /drone-data/cr8_data/etc"
cat > /tmp/config.txt << 'EOF'
param set MC_ROLLRATE_P 0.15
param set MPC_THR_HOVER 0.50
EOF
scp /tmp/config.txt root@<RDK_IP>:/drone-data/cr8_data/etc/config.txt
```

Reboot. BSON params from QGC override this file.

### Add optional modules (extras.txt)

```bash
cat > /tmp/extras.txt << 'EOF'
gyro_calibration start
EOF
scp /tmp/extras.txt root@<RDK_IP>:/drone-data/cr8_data/etc/extras.txt
```

Reboot.

---

## Advanced

### Detailed Toolchain Setup

**ARM GNU Toolchain 13.3:**

```bash
cd /tmp
wget https://developer.arm.com/-/media/Files/downloads/gnu/13.3.rel1/binrel/arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi.tar.xz
sudo mkdir -p /opt/toolchains/gcc_arm/13_3-Rel1
sudo tar -xf arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi.tar.xz \
  -C /opt/toolchains/gcc_arm/13_3-Rel1 --strip-components=1
/opt/toolchains/gcc_arm/13_3-Rel1/bin/arm-none-eabi-gcc --version
```

**CA55 agent — two supported toolchains.** The agent builds via `tools/build_app.sh agent`;
the mode is chosen by `RZV2H_AGENT_TOOLCHAIN_MODE` (`auto` | `poky` | `docker`, default `auto`):

- **Option A — Poky SDK 3.1.31** (default in `auto`): install to `/opt/toolchains/poky/3.1.31`;
  the path is declared in [`products/drone.yaml`](../src/renesas-robotics-platform/products/drone.yaml)
  under `toolchain:`. **The SDK must be built from `core-image-weston`** (or any image that
  carries the OpenAMP/libmetal layer) — a *minimal*-image SDK omits those headers and the
  agent build fails with `fatal error: metal/sys.h: No such file or directory`. The
  installer always contains `core-image-weston`; the board-variant/VLP parts vary, so match
  it with a glob: `poky-glibc-x86_64-core-image-weston-aarch64-rzv2h-*-toolchain-3.1.31.sh`.
- **Option B — Docker (no SDK install needed)**: set `RZV2H_AGENT_TOOLCHAIN_MODE=docker`
  with `CC`/`CXX`/`SDKTARGETSYSROOT` from the cross-build image
  `ghcr.io/renesas-rdk/rzv2h_ubuntu_xbuild:latest`. Use this when no Poky SDK is available.

> **Do not commit the Poky SDK installer.** The `*-toolchain-3.1.31.sh` file is >1 GB and
> bundles vendored Yocto/Renesas binaries — it must stay out of git (it is `.gitignore`d).
> Obtain it from Renesas, or build it from Yocto following
> [How to build RZ/V2H AI SDK Source Code](https://renesas-rz.github.io/rzv_ai_sdk/5.00/howto_build_aisdk_v2h.html)
> (`MACHINE=rzv2h-evk-ver1 bitbake core-image-weston -c populate_sdk`; the `.sh` lands in
> `build/tmp/deploy/sdk/`).

### Docker Build — CR8 dev container (Optional)

```bash
docker compose build
docker compose up -d
docker compose exec dev bash
./compile.sh build
```

### VSCode Debug Setup

1. Install extensions: C/C++ Extension Pack, CMake Tools, Cortex Debug
2. Set `TOOLCHAIN_BASE_PATH` environment variable
3. Run CMake to generate `compile_commands.json`: `cmake -B build -G Ninja -DCMAKE_TOOLCHAIN_FILE=cross.cmake`
4. Press `F5` to start GDB debugging via J-Link

### Troubleshooting

**CMake can't find toolchain:**
```bash
echo $TOOLCHAIN_BASE_PATH
# Should show: /opt/toolchains/gcc_arm/13_3-Rel1
```

**Missing Python packages:**
```bash
pip3 install --user empy pyyaml
```

**`pip install` fails with `error: externally-managed-environment` (PEP 668):**

Debian/Ubuntu ships Python >= 3.11 with system pip locked against `--user`/global installs
outside a venv. `compile.sh` (`ensure_python_build_dependencies`) already detects this and
retries with `--break-system-packages` (safe here — these are build-only tools, not system
packages). If you see this error from a *manual* `pip3 install`, add the flag yourself:
```bash
pip3 install --user --break-system-packages empy==3.3.4 pyyaml kconfiglib
```

**CustomXRCEAgent link fails with `undefined reference to 'SSL_*@OPENSSL_3.0.0'` / `'*@GLIBC_2.3x'`:**

The agent's FastDDS/FastCDR SuperBuild (`board/ca55/agent/build_micro_xrce_canonical/`) is
cached across builds and is **not** reconfigured once `libmicroxrcedds_agent.so` exists — see
`build_micro_xrce_superbuild.sh`. If that cache was ever produced with a different toolchain
than the one this build uses (e.g. it was built in Docker mode — `RZV2H_AGENT_TOOLCHAIN_MODE=docker`,
generic `aarch64-linux-gnu-g++` — and you now build in Poky mode, or vice versa, or the directory
was copied over from another machine/container), the cached `libfastdds.so` links fine on its own
but is ABI-incompatible with a `CustomXRCEAgent` built against the other toolchain's glibc/OpenSSL.
`compile.sh` now detects this mismatch automatically (`check_ca55_agent_toolchain_consistency`,
by comparing `CMAKE_CXX_COMPILER` in the cached `CMakeCache.txt` against the toolchain mode this
run expects) and forces a clean SuperBuild. To force it yourself:
```bash
CLEAN_XRCE_SUPERBUILD=1 ./tools/build_app.sh agent
# or: rm -rf board/ca55/agent/build_micro_xrce_canonical && ./tools/build_app.sh agent
```
See [Detailed Toolchain Setup](#detailed-toolchain-setup) above for the Poky-vs-Docker modes.

**Rebuild after moving/renaming the repo directory (e.g. `~/workspace-local` → `~/workspace`):**

CMake bakes absolute paths into its caches. `Debug/` (CR8/PX4) and
`board/ca55/agent/build_platform/` (CustomXRCEAgent) are wiped and reconfigured on every
`./compile.sh rebuild` / agent build, so they self-heal automatically. The one directory that
does **not** auto-wipe is the FastDDS/FastCDR SuperBuild
(`board/ca55/agent/build_micro_xrce_canonical/`) — the toolchain-mismatch guard above also
catches most cases of this, but if you hit unrelated "file not found" errors referencing the old
path after a move, `rm -rf board/ca55/agent/build_micro_xrce_canonical` and rebuild.

**Git submodule errors:**
```bash
git submodule deinit -f .
git submodule update --init --recursive
```

**ccache not working:**
```bash
ccache -C  # Clear
ccache -z  # Reset stats
```

**Kernel panics on cold power-on (hangs at "Starting kernel ..." or at `[0.000000]`):**

The yocto 6.10.14 kernel is built with `CONFIG_PROVE_LOCKING=y` (lockdep). On cold power-on, the lockdep class cache for `cpu_hotplug_lock` contains uninitialized DRAM data, causing a NULL-ptr dereference in `print_lockdep_cache` inside `mm_core_init`. The panic is identical every cold boot:
```
WARNING: bad unlock balance detected!
Kernel panic - not syncing: Attempted to kill the idle task!
```
With `panic=1` in `bootargs` the board self-recovers in ≤3 attempts.

**Root fix** — rebuild kernel without lockdep (add to your Yocto kernel `.cfg` fragment):
```
CONFIG_PROVE_LOCKING=n
CONFIG_LOCKDEP=n
CONFIG_DEBUG_LOCKDEP=n
```
These are debug-only features with no benefit in production flight firmware.

**USB camera: high streaming latency / xHCI DMA errors in dmesg:**
```
xhci-renesas-hcd 15860000.usb: WARN: HC couldn't access mem fast enough for slot 1 ep 2
xhci-renesas-hcd 15860000.usb: ERROR Transfer event TRB DMA ptr not part of current TD
```
Root cause: a Logitech camera in YUYV mode streams **18.4 MB/s** of uncompressed isochronous USB data (640×480 @ 30 fps × 2 bytes/px). The RZ/V2H xHCI controller shares the AXI bus with DRP-AI and the OMX encoder; when all three run concurrently the xHCI DMA starves, stalling isochronous transfers and causing TRB ring corruption.

Fix: the `CustomXRCEAgent` camera driver negotiates **MJPEG** format first (≈2–5 MB/s, 4–8× less bandwidth), falling back to YUYV only if the camera does not support MJPEG. Verify with:
```bash
v4l2-ctl --list-formats-ext -d /dev/video0   # confirm MJPEG listed
dmesg | grep -i "camera\|xhci"               # should see "Negotiated format: MxN MJPEG"
```

---

## References

- [HARDWARE.md](HARDWARE.md) — Pinout, wiring, BOM
- [PX4 Docs](https://docs.px4.io/)
- [Renesas RZ/V2H](https://www.renesas.com/en/products/rz-v2h)
- [ARM GNU Toolchain](https://developer.arm.com/documentation/)
