# cr8_rproc_debug — reload CR8 firmware from Linux (CA55), no CA55 reboot

Iterate CR8 firmware fast: `stop` / `start` / reload the CR8 (FreeRTOS + PX4 / motor-ctrl) from
Linux on the CA55 via the remoteproc framework — **without** power-cycling or rebooting the CA55.
Production keeps the normal U-Boot cold-boot path; this is a debug aid.

Works on **any RZ/V2H RDK project** (drone, robot, arm, dog, hand) — they share the same SoC
(CA55 + CR8 + OpenAMP). The tooling lives in the platform so every project that pins the platform
gets it, and it is **host-independent**: `rz_cr8_rproc.ko` is committed **prebuilt** for the current
board kernel; you only rebuild it when the RDK kernel version changes.

> Validated on RZ/V2H RDK (kernel 6.10.14-yocto): `state=running`, full PX4 boot on the CR8 UART,
> reload loop ~35–55 ms, no CA55 reboot.

## Why no kernel rebuild is needed

The board kernel already ships `CONFIG_RZ_REMOTEPROC=y`, but the built-in `rz-rproc` driver only
matches `renesas,rz-cm33` — so a CR8 device tree node never binds. This out-of-tree
`rz_cr8_rproc.ko` matches `renesas,rz-cr8` only and coexists with the built-in cm33 driver. The CR8
is brought up with direct CPG register writes (the same sequence as the U-Boot `robot` env), so no
clock/reset framework support is required. See the header comment in `rz_cr8_rproc.c`.

## Contents

| File | Purpose |
|------|---------|
| `rz_cr8_rproc.ko` | **Prebuilt module** for the current board kernel (vermagic embedded) |
| `rz_cr8_rproc.c`, `Makefile`, `build.sh` | Module source + cross-build (rebuild on kernel bump) |
| `inject_cr8_rproc_node.py` | Add the `cr8_0` node to **any** RDK DTB (auto-discovers cpg/sysc phandles) |
| `mk_rproc_elf.sh` | Pack `<project>/Debug/*_itcm.bin` + `*_sdram.bin` into a clean remoteproc ELF |
| `install.sh <ip>` | One-time per-board setup (deploy + load module) |
| `reload.sh <ip>` | The iterate loop (stop agent → reload CR8 → start agent) |

## One-time integration (per project)

1. **Put the `cr8_0` node into the project's DEFAULT DTB.** The node is inert until the module is
   loaded (just an unbound platform device), so it is safe as the default — production still
   cold-boots the CR8 from U-Boot.
   ```bash
   inject_cr8_rproc_node.py <project>/<board>.dtb /tmp/out.dtb && mv /tmp/out.dtb <project>/<board>.dtb
   ```
   (Drone: already done — the node is in `r9a09g057h4-rdk-ver1-disabled-spi-gpt-serial-i2c-canfd.dtb`.)
   Reflash / redeploy that DTB as usual.
2. **Set up the board:**
   ```bash
   ./install.sh <BOARD_IP>     # checks vermagic, forges ELF, deploys .ko + ELF, loads module
   ```
   You should then see `remoteproc1 name=cr8_0 state=offline`.

## Debug loop (after each CR8 firmware rebuild)

```bash
# rebuild CR8 firmware (compile.sh), then:
./reload.sh <BOARD_IP>         # forge ELF + scp to /lib/firmware + stop agent → reload CR8 → start agent

# read CR8 logs over UART:   stty -F /dev/ttyUSB0 115200 raw -echo; cat /dev/ttyUSB0
# check DDS:                 ssh root@<ip> 'source /opt/ros/jazzy/setup.bash; ros2 topic list | grep fmu'
```
Manual: `echo <elf> > /sys/class/remoteproc/remoteproc1/firmware; echo start > /sys/class/remoteproc/remoteproc1/state`.

## When the RDK kernel version changes

The module only loads if its vermagic matches the running board kernel. Rebuild and re-commit:
```bash
KDIR=<kernel-devel-tree-for-new-kernel> ./build.sh
```
`install.sh` verifies vermagic and tells you if a rebuild is needed.

## rpmsg / DDS after a reload

This platform does **not** use kernel rpmsg / `/dev/rpmsg`. The OpenAMP master is the userspace
`CustomXRCEAgent` over UIO + MHU (`uio*=rsctbl/vring/shm/mbox`). The CR8 populates its own resource
table at boot and the agent reads it via UIO. So the kernel remoteproc "no resource table" warning is
harmless, and no PROGBITS/`.kick` work is required. To bring DDS back after a reload, the agent must
re-sync in the right order — handled by `reload.sh`: **stop agent → reload CR8 → start agent**.

## Limitations vs U-Boot cold-boot (important)

1. **Params/config/extras are not loaded.** The U-Boot `robot` env also loads `params` →
   `0x41710000`, `config.txt` → `0x41720000`, `extras.txt` → `0x41730000` from SD. The remoteproc ELF
   only loads ITCM + SDRAM, so a reloaded CR8 runs with **default params** (UART shows
   `find failed for PWM_MAIN_*`). *(TODO: append these blobs to the ELF/reload if full parity is needed.)*
2. **Warm reset — peripherals/sensors are not power-cycled.** SPI IMUs/baro may need their own
   re-init after a warm CR8 reset (UART may show `Accel TIMEOUT`). U-Boot always runs after power-on,
   so sensors are fresh there.
3. One-time setup is required (module + the `cr8_0` node in the DTB). Production is unaffected.

## Safety

- Production cold-boot (U-Boot) is untouched; the `cr8_0` node is inert without the module.
- Only load firmware that belongs to the board. `echo start` runs the CR8 firmware — ensure motors /
  ESCs are safe before reloading.
