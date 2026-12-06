# U-Boot Configuration via `/boot/uEnv.txt` (Renesas stock mechanism)

How to configure U-Boot for the drone (load PX4 on CR8, wait for the handshake, then boot Linux) on the RZ/V2H RDK **without modifying the IPL, without writing SPI flash, and without any tool on the board**. The configuration is one text file on the SD card, which fits the goal of shipping customers an SD card image plus the prebuilt IPL images with no Yocto build or compile.

This is the recommended method. The libubootenv alternative is described in [UBOOT_FW_ENV_TOOLS.md](UBOOT_FW_ENV_TOOLS.md).

## Status

| Item | State |
|------|-------|
| Mechanism confirmed from the stock U-Boot environment | Yes (read from the board) |
| The draft `uEnv.txt` below | **Untested.** Open decisions are listed in section 4. |

## 1. How it works

Dumping the stock default environment (`env default -a`, then `printenv`, without `saveenv`) shows:

```
bootcmd=run envboot;run prodsdboot
envboot=mmc dev ${mmcdev}; if mmc rescan; then echo SD/MMC found on device ${mmcdev};if run loadbootenv; then echo Loaded env from ${fdtfile};run importbootenv;fi;fi;
loadbootenv=ext4load mmc ${mmcdev}:${mmcpart} ${env_addr} ${fdtfile}
importbootenv=echo Importing environment from mmc${mmcdev} ...; env import -t ${env_addr} ${filesize}
fdtfile=boot/uEnv.txt      mmcdev=0      mmcpart=2
```

- On every boot, U-Boot loads `boot/uEnv.txt` from SD partition 2 (`/boot/uEnv.txt` in Ubuntu) and imports its `key=value` lines. Imported values override the saved ones.
- The stock environment does **not** define `prodsdboot` (the second command in `bootcmd`). Renesas' `uEnv.txt` defines it, and that is what boots Linux today.
- The `bootcmd` string is already executing when the import happens, so a `bootcmd` in `uEnv.txt` cannot take effect on that boot. Override `prodsdboot` and the helper variables it uses.

The customer's boards keep the stock environment in SPI flash, so everything the drone needs must come from this file.

## 2. Stock `uEnv.txt` on the board

Image: Ubuntu 24.04.4 LTS. The stock file defines `mmc_args`, `mmc_image`, `mmc_fdt`, `mmc_codec`, `mmc_opencv`, three `apply_ov_*` overlay helpers, `mmc_ovfdt`, and:

```
prodsdboot=run mmc_args; run mmc_image; run mmc_codec; run mmc_opencv; run mmc_ovfdt;
```

`mmc_ovfdt` loads the DTB, applies overlays and runs `booti`. Keep a copy of the original file before changing anything.

## 3. Draft `uEnv.txt`

Changes relative to stock:

- `prodsdboot` also zeroes the handshake word, runs `px4` (load and release CR8) and `cr8wait` (poll for `0xDEADBEEF` at `0x41500000`).
- `mmc_args` gains the flags from [SETUP.md](SETUP.md): `clk-ignore-unused panic=1 usbcore.autosuspend=-1`.
- New variables: `px4_rst`, `px4_fw`, `px4_cfg`, `px4`, `cr8wait`. Values are copied from SETUP.md with the `\` continuations removed, so each variable is on one line. I split `px4` into three sub-variables for readability. The register sequence is unchanged.

Keep every variable on a single line. It is not confirmed that this U-Boot's text import accepts `\` continuations.

```
# uEnv.txt for RZV2H RDK drone image: stock Renesas boot flow + PX4 CR8 load/handshake
#enable_overlay_audio_codec=1
enable_overlay_can=0
#enable_overlay_spi=1
mmc_overlays=boot/dtb/renesas/overlays
mmc_args=setenv bootargs 'rw rootwait earlycon root=/dev/mmcblk0p2 clk-ignore-unused panic=1 usbcore.autosuspend=-1'
mmc_image=ext4load mmc 0:2 0x48080000 boot/Image
mmc_fdt=ext4load mmc 0:2 0x48000000 boot/dtb/renesas/rzv2h-rdk-ver1-cr8.dtb
mmc_codec=ext4load mmc 0:2 0xC7D00000 boot/Codec_Bin.bin
mmc_opencv=ext4load mmc 0:2 0xC0000000 boot/OpenCV_Bin.bin
apply_ov_audio=<unchanged stock line>
apply_ov_can=<unchanged stock line>
apply_ov_spi=<unchanged stock line>
apply_ov_gpu=ext4load mmc 0:2 ${dtbo_addr} ${mmc_overlays}/rzv2h-rdk-1.0-gpu-fix.dtbo && fdt apply ${dtbo_addr} && fdt rm /soc/gpu@14850000 power-domains || echo WARN: Failed to apply gpu overlay;
mmc_ovfdt=if run mmc_fdt; then fdt addr ${dtb_addr}; fdt resize 0x10000; run apply_ov_gpu; run apply_ov_audio; run apply_ov_can; run apply_ov_spi; booti ${image_addr} - ${dtb_addr}; else echo WARN: Cannot load the DT; fi;
px4_rst=mw.l 0x10420D24 0x04000000; mw.l 0x10420600 0xE000E000; mw.l 0x10420604 0x00030003; mw.l 0x10420908 0x1FFF0000; mw.l 0x10420C44 0x003F0000; mw.l 0x10420C14 0x00000000; mw.l 0x10420908 0x10001000; mw.l 0x10420C48 0x00000020; mw.l 0x10420908 0x1FFF1FFF; mw.l 0x10420C48 0x00000000;
px4_fw=ext4load mmc 0:2 0x12040000 boot/cr8_data/rzv2h_px4_freertos_itcm.bin; ext4load mmc 0:2 0x41008000 boot/cr8_data/rzv2h_px4_freertos_sdram.bin;
px4_cfg=mw.l 0x41700000 0x00000000; mw.l 0x41710000 0x00000000; if ext4load mmc 0:3 0x41710008 cr8_data/params; then mw.l 0x41710000 ${filesize}; fi; mw.l 0x41720000 0x00000000; if ext4load mmc 0:3 0x41720008 cr8_data/etc/config.txt; then mw.l 0x41720000 ${filesize}; fi; mw.l 0x41730000 0x00000000; if ext4load mmc 0:3 0x41730008 cr8_data/etc/extras.txt; then mw.l 0x41730000 ${filesize}; fi;
px4=dcache off; run px4_rst; run px4_fw; run px4_cfg; mw.l 0x10420C14 0x00000003; dcache on;
cr8wait=dcache off; setenv cr8ok 0; for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do if test ${cr8ok} = 0; then if itest.l *41500000 == deadbeef; then setenv cr8ok 1; echo cr8_ready; else sleep 0.25; fi; fi; done; dcache on; if test ${cr8ok} = 0; then echo cr8_handshake_timeout; md.l 0x41500000 1; fi
prodsdboot=mw.l 0x41500000 0x00000000; run mmc_args; run mmc_image; run mmc_codec; run mmc_opencv; run px4; run cr8wait; sleep 3; dcache flush; run mmc_ovfdt;
```

In the real file, paste the three `<unchanged stock line>` entries (`apply_ov_audio`, `apply_ov_can`, `apply_ov_spi`) exactly as they appear in the board's current `/boot/uEnv.txt`. `mmc_fdt`, `apply_ov_gpu` and `mmc_ovfdt` are the GPU fix from [DTB_GPU_OVERLAY.md](DTB_GPU_OVERLAY.md). That document also covers installing the custom DTB as `rzv2h-rdk-ver1-cr8.dtb` and the overlay file.

## 4. Open decisions (resolve before shipping)

1. **Device tree.** The stock file loads `boot/dtb/renesas/rzv2h-rdk-ver1.dtb`. [SETUP.md](SETUP.md) copies the custom DTB `r9a09g057h4-rdk-ver1-disabled-spi-gpt-serial-i2c-canfd.dtb` over `.../r9a09g057h4-rdk-ver1.dtb`. **That custom DTB does not work as a drop-in replacement on the Ubuntu 24.04 image.** Booting with it produces `mali 14850000.gpu: __pm_clk_enable: failed to enable clk ..., error -108`. Its GPU node uses a different binding from the Ubuntu image's DTB (`clock-names = "gpu_clk","gpu_axi_clk","gpu_ace_clk"` plus a `power-domains` entry, versus `"gpu","bus","bus_ace"` and no power domain), so it was built for a different kernel. The draft keeps the stock DTB (`rzv2h-rdk-ver1.dtb`) until a DTB for this kernel exists. A device tree overlay applied by U-Boot (`fdt apply`, already used by the stock `apply_ov_*` helpers) would be less fragile than a full replacement DTB.
2. **CAN overlay.** The draft sets `enable_overlay_can=0`. This needs checking. Comparing the two DTBs, the custom one has `can@12440000` `channel0` and `channel3` set to `okay` where the stock DTB has them `disabled` (the stock image enables them through the CAN overlay), so the claim that the custom DTB disables CANFD is not confirmed. Decide this once the CR8 peripheral list is settled.
3. **Partition 3.** `px4_cfg` reads `params`, `config.txt` and `extras.txt` from `mmc 0:3`, but this card only has partitions 1 and 2 (`mmc part` and `lsblk` agree). Those loads are skipped, so `config.txt` is not applied. Either add a data partition to the customer image, or load them from p2 (for example `boot/cr8_data/config.txt`). Both choices need a matching change in `prepare_board.sh` and [SD_CONFIG.md](SD_CONFIG.md).
4. **Codec and OpenCV addresses.** The Ubuntu `uEnv.txt` loads them at `0xC7D00000` (codec) and `0xC0000000` (OpenCV), but the stock default environment has `codaddr=0xAFD00000` and `ocaaddr=0xA8000000`. The DTBs disagree too: the Ubuntu image's `rzv2h-rdk-ver1.dtb` reserves `OpenCVA@A8000000` and `DRP-Codec@AFD00000`, while the custom DTB reserves `OpenCVA@C0000000` and `DRP-Codec@C7D00000`. The draft keeps the `uEnv.txt` values, which is what the image boots with today. Confirm which addresses the DRP-AI side expects.

## 5. Testing safely

The developer board's SPI environment currently holds an older customised `bootcmd`, which would hide the new `uEnv.txt`. To simulate a customer board:

1. Save the current `printenv` output from the U-Boot prompt first.
2. Run `env default -a`, then `saveenv`. This writes only U-Boot's own environment sector (the same thing earlier `saveenv` calls did), not the IPL.
3. Back up the stock file: `sudo cp /boot/uEnv.txt /boot/uEnv.txt.orig`.
4. Put the new `uEnv.txt` in place and make sure `/boot/cr8_data/*.bin` exist (`./compile.sh deploy-cr8`).
5. Reboot and watch the serial console for `Loaded env from boot/uEnv.txt`, then `cr8_ready` (or `cr8_handshake_timeout`), then Linux booting.

First check that the mechanism works at all with a harmless file:

```bash
echo 'uenv_test=hello' | sudo tee /boot/uEnv.txt     # after backing up the real one
sudo reboot
# at the U-Boot prompt:  printenv uenv_test   ->  uenv_test=hello
```

**Recovery** if the board does not boot Linux: press a key within the 2-second `bootdelay` to reach the U-Boot prompt and boot manually. Or put the SD card in a PC and restore `boot/uEnv.txt.orig`. Redefining `prodsdboot` replaces the stock boot flow, so a mistake in it can stop Linux from booting.

Never attach propellers during bench, vision or flight-control development.

## 6. Customer image checklist

- `boot/uEnv.txt` with the final content from section 3, once section 4 is resolved.
- `boot/cr8_data/rzv2h_px4_freertos_itcm.bin` and `rzv2h_px4_freertos_sdram.bin` (from `./compile.sh deploy-cr8`).
- The custom DTB, and kernel and codec/OpenCV files as in the stock image.
- Whatever holds `config.txt`, `extras.txt` and `params` (decision 3).
- The customer's IPL images flashed as usual. Nothing in this method modifies them.
