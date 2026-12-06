# U-Boot Environment from Linux: libubootenv (`fw_printenv` / `fw_setenv`)

How to cross-build `fw_printenv` and `fw_setenv` for the RZ/V2H RDK, and why they are **not** the recommended way to configure U-Boot for a customer image on this board. For the recommended method see [UBOOT_UENV_TXT.md](UBOOT_UENV_TXT.md).

## Status

| Item | State |
|------|-------|
| Static `fw_printenv` builds with the Poky 3.1.31 SDK | Done |
| Binary runs on the board (`fw_printenv --version` prints `0.3.8 776`) | Done |
| `/etc/fw_env.config` | **Not created.** Without it, `fw_printenv` prints `Cannot initialize environment`. |
| Reading or writing the real U-Boot environment | **Not done, not verified** |

## Why this is risky on this board

U-Boot on the RDK keeps its saved environment in **SPI flash**, not on the SD card:

```
Loading Environment from SPIFlash... SF: Detected mt25qu512a ... total 64 MiB
Environment size: 3344/131068 bytes
```

The same flash chip holds the IPL (BL2 and the FIP). Linux sees it as MTD devices (`mtdblock0` 116.5K, `mtdblock1` 1.8M, `mtdblock2` 128K, `mtdblock3` 14M). The 128K `mtdblock2` matches the 0x20000-byte environment size, but that is an inference. It has not been confirmed.

- `fw_setenv` with a wrong `/etc/fw_env.config` can erase or overwrite IPL data and **brick the board**. The IPL cannot be rebuilt here.
- The environment lives in SPI flash, so it cannot be carried in an SD card image. A customer who receives an SD image and IPL images would have to run `fw_setenv` on every board.

Use this method only for development or inspection, and only after the verification steps below.

## 1. Cross-build (static binary)

The Poky SDK is at `/opt/poky/3.1.31`. The SDK has no libyaml, so build without YAML support. YAML is only needed for libubootenv's optional YAML config format, not the classic `/etc/fw_env.config`.

Clone libubootenv (version 0.3.8 was used):

```bash
git clone https://github.com/sbabic/libubootenv.git
cd libubootenv
source /opt/poky/3.1.31/environment-setup-aarch64-poky-linux
```

### Why not the normal CMake build

A CMake build with `-DNO_YML_SUPPORT=ON` works, but the result is a dynamically linked binary with two problems on this board:

- It requests the loader `/lib64/ld-linux-aarch64.so.1`. The board runs Ubuntu 24.04, which only has `/lib/ld-linux-aarch64.so.1`. Running the binary gives `cannot execute: required file not found`.
- It needs `libubootenv.so.0` copied to the board, and it carries an RPATH to the build directory.

Build one static executable instead:

```bash
$CC -static -O2 -std=gnu99 -DNO_YAML_SUPPORT -DVERSION=\"0.3.8\" -Isrc \
    src/fw_printenv.c src/uboot_env.c src/uboot_mtd.c src/extended_config.c src/common.c \
    -lz -o fw_printenv
$STRIP fw_printenv
file fw_printenv      # expect: ELF 64-bit ... ARM aarch64 ... statically linked
```

`$CC` already contains the SDK's `--sysroot` and machine flags. `libz.a` and `libc.a` are present in the SDK sysroot.

### CMake problems seen along the way

| Error | Cause | Fix |
|-------|-------|-----|
| `Could not find toolchain file: /usr/share/cmake/OEToolchainConfig.cmake` | `$OECORE_NATIVE_SYSROOT` was empty. The Poky environment was not sourced in that shell. | `source` the environment script in the same shell, or use the full path `/opt/poky/3.1.31/sysroots/x86_64-pokysdk-linux/usr/share/cmake/OEToolchainConfig.cmake`. Delete the `build/` directory afterwards, because the failed run leaves a cache. |
| `yaml.h: No such file or directory` | libyaml is not in the SDK sysroot. | Configure with `-DNO_YML_SUPPORT=ON`, or use the static build above. |

## 2. Deploy to the board

```bash
scp fw_printenv root@<RDK_IP>:/usr/sbin/fw_printenv
ssh root@<RDK_IP> 'ln -sf fw_printenv /usr/sbin/fw_setenv; fw_printenv --version'
```

No library needs to be copied. A reboot is not needed.

## 3. Verify before configuring (read-only checks)

These do not write anything:

```bash
cat /proc/mtd
sudo hexdump -C /dev/mtd2 | head -5      # expect a 4-byte CRC, then text such as "baudrate=115200"
```

At the U-Boot prompt, also run `env info` and `printenv`, and note the boot log line `Loading Environment from ...`.

Only if the hexdump clearly shows the environment on a single MTD partition, create `/etc/fw_env.config`. The format is `<device> <offset> <environment size> [sector size]`. A possible shape, which is a guess until the checks above confirm it:

```
/dev/mtd2   0x0   0x20000   0x10000
```

Then run `fw_printenv` (read-only) and check that the output matches what U-Boot's `printenv` shows. Do not run `fw_setenv` until the two match exactly. Back up the output first, and keep a copy of the whole environment partition (`sudo cat /dev/mtd2 > env-backup.bin`).

## 4. Batch changes

`fw_setenv --script <file>` applies variables from a file, with one `key value` pair per line. Avoid `\` line continuations, as the script format has none. Changes are written straight to flash. A reboot is needed for U-Boot to use them.

## When to use this

- Fine for inspecting the environment on a development board.
- Not recommended for customers. Use [UBOOT_UENV_TXT.md](UBOOT_UENV_TXT.md) instead, which needs no SPI flash writes.
