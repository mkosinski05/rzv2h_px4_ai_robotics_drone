# Fixing the Mali GPU on the CR8 custom DTB (device tree overlay)

## Problem

Booting the Ubuntu 24.04 image with `r9a09g057h4-rdk-ver1-disabled-spi-gpt-serial-i2c-canfd.dtb` in place of `rzv2h-rdk-ver1.dtb` floods the console with:

```
mali 14850000.gpu: __pm_clk_enable: failed to enable clk 000000006e203667, error -108
```

Comparing the two decompiled DTBs, the GPU node (`/soc/gpu@14850000`) is the only part that differs in a way that matters for the Mali driver:

| | Ubuntu image's `rzv2h-rdk-ver1.dtb` | Custom DTB |
|---|---|---|
| `clock-names` | `"gpu", "bus", "bus_ace"` | `"gpu_clk", "gpu_axi_clk", "gpu_ace_clk"` |
| `power-domains` | none | `<&cpg>` |

The custom DTB appears to have been built for a different kernel (the Yocto 6.10 vendor kernel). This is the most likely cause of the error, but it has **not been confirmed on the board**.

## Fix

Make the custom DTB's GPU node identical to the stock one, using the U-Boot overlay mechanism the stock image already uses (`fdt apply`):

1. An overlay, [`board/ca55/dtb/overlays/rzv2h-rdk-1.0-gpu-fix.dts`](../board/ca55/dtb/overlays/rzv2h-rdk-1.0-gpu-fix.dts), sets `clock-names = "gpu", "bus", "bus_ace"`.
2. A U-Boot `fdt rm /soc/gpu@14850000 power-domains` removes the extra property. **A device tree overlay can override a property but cannot delete one**, so this step cannot be part of the `.dtbo`.

Overlay source:

```dts
/dts-v1/;
/plugin/;

/ {
	fragment@0 {
		target-path = "/soc/gpu@14850000";
		__overlay__ {
			clock-names = "gpu", "bus", "bus_ace";
		};
	};
};
```

The compiled `rzv2h-rdk-1.0-gpu-fix.dtbo` (196 bytes) is next to the source, so customers do not need to compile anything.

### Rebuilding the `.dtbo` (only if you edit the source)

```bash
cd board/ca55/dtb/overlays
dtc -@ -I dts -O dtb -o rzv2h-rdk-1.0-gpu-fix.dtbo rzv2h-rdk-1.0-gpu-fix.dts
```

### Offline verification (done)

On a copy of the custom DTB, applying the overlay with `fdtoverlay` and removing the property with `fdtput -d` gives a GPU node that is identical to the stock one. The comparison ignored phandle numbers, which differ between the two DTBs. `fdtget` reports `clock-names` as `gpu bus bus_ace`. This checks the DTB edit only. It has not been booted.

## Install on the board

Keep the stock DTB untouched and give the custom one its own name:

```bash
sudo cp r9a09g057h4-rdk-ver1-disabled-spi-gpt-serial-i2c-canfd.dtb /boot/dtb/renesas/rzv2h-rdk-ver1-cr8.dtb
sudo cp rzv2h-rdk-1.0-gpu-fix.dtbo /boot/dtb/renesas/overlays/
```

If you overwrote `/boot/dtb/renesas/rzv2h-rdk-ver1.dtb` with the custom DTB earlier, restore the original. A copy named `rzv2h-rdk-ver1.dtb` is in the repo root (dated 25 Oct). Confirm it is the original before copying it back.

## Change `/boot/uEnv.txt`

Back up first: `sudo cp /boot/uEnv.txt /boot/uEnv.txt.orig`.

Compared with the stock file, change one line, add one, and replace one.

1. Replace `mmc_fdt` so it loads the custom DTB:

   ```
   mmc_fdt=ext4load mmc 0:2 0x48000000 boot/dtb/renesas/rzv2h-rdk-ver1-cr8.dtb
   ```

2. Add `apply_ov_gpu`, in the same style as the stock `apply_ov_*` lines:

   ```
   apply_ov_gpu=ext4load mmc 0:2 ${dtbo_addr} ${mmc_overlays}/rzv2h-rdk-1.0-gpu-fix.dtbo && fdt apply ${dtbo_addr} && fdt rm /soc/gpu@14850000 power-domains || echo WARN: Failed to apply gpu overlay;
   ```

3. Replace `mmc_ovfdt` so it runs `apply_ov_gpu` right after `fdt resize`. This is the stock line with `run apply_ov_gpu;` added:

   ```
   mmc_ovfdt=if run mmc_fdt; then fdt addr ${dtb_addr}; fdt resize 0x10000; run apply_ov_gpu; run apply_ov_audio; run apply_ov_can; run apply_ov_spi; booti ${image_addr} - ${dtb_addr}; else echo WARN: Cannot load the DT; fi;
   ```

Notes:

- If `fdt rm` finds no `power-domains` property, the `WARN: Failed to apply gpu overlay` message prints even though the overlay itself applied.
- These lines belong in the same file as the CR8 boot variables from [UBOOT_UENV_TXT.md](UBOOT_UENV_TXT.md). Both documents modify `mmc_ovfdt` and `mmc_fdt`, so merge them rather than adding duplicate lines. The draft in that document already contains these three lines.
- Keep every variable on one line. The text import has not been confirmed to accept `\` continuations.

## Check it worked

At boot, watch the serial console for `WARN: Failed to apply gpu overlay`. It should not appear. Then in Linux:

```bash
dmesg | grep -i -E "mali|pm_clk"                              # no "error -108" lines
tr '\0' ' ' < /proc/device-tree/soc/gpu@14850000/clock-names  # gpu bus bus_ace
ls /proc/device-tree/soc/gpu@14850000/                        # no power-domains entry
```

If the `-108` errors continue after the node matches the stock one, the cause is elsewhere. Candidates are the other changes in the custom DTB (disabled nodes, `cr8_0` node, reserved memory). Send the `dmesg` output and we can narrow it down.

## Recovery

If the board does not boot Linux, press a key within `bootdelay` for the U-Boot prompt, or restore `boot/uEnv.txt.orig` from a PC. Never attach propellers during bench, vision or flight-control development.
