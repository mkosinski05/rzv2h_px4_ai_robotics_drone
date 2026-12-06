# RZ/V2H drone — new sensor set status

Status of the new sensor set (replaces the legacy MPU9250 + BMP280) and the
debug-UART bring-up aid. Verified on board 192.168.0.140 (borrowed WL board) via
the P52 debug-UART console, 2026-06-19 (debug TX has since moved to P50 — see
below).

> **Changing the sensor set no longer needs a firmware rebuild.** The mag / IMU / baro
> driver starts and the EKF/sensor params now live on the SD card in `config.txt`
> (boot step 3). Edit `/drone-data/cr8_data/etc/config.txt` and reboot. See
> **[SD_CONFIG.md](SD_CONFIG.md)** and the templates in
> [`config-examples/`](config-examples/).

## Sensors

| Sensor | Bus / addr | Driver | Status |
|--------|-----------|--------|--------|
| 3× ICM-45688 IMU (accel+gyro) | SPI0, SSL0/1/2 (`-c 1/2/3`) | `icm45686` | ✅ Working — accel reads gravity (Z≈−9.8), gyro ≈0 at rest, 3 distinct device_ids, sustained, `bad_transfer=0` |
| BMM150 mag | I2C7 @ 0x10 | `bmm150` | ✅ Working |
| 2× ICP-20100 baro | I2C7 @ 0x63 (AD0=0), 0x64 (AD0=1) | `icp201xx` | ❌ Not working yet — see below |

### ICM-45688: accel fix
The PX4 `icm45686` driver had an operator-precedence bug in the 20-bit hi-res
accel reassembly: `HIGHRES_x_LSB & 0xF0 >> 4` parses as `& (0xF0>>4)` = `& 0x0F`
(the gyro nibble) because `>>` binds tighter than `&`. Gyro published (it uses
`& 0x0F` and has no `-524288` sentinel) but accel reassembled to the invalid
marker and was dropped → "Accel #N fail: TIMEOUT". Fixed with parentheses:
`(HIGHRES_x_LSB & 0xF0) >> 4` (accel_x/y/z). ICM-45688 returns WHO_AM_I 0xE9
(same as ICM-45686) — no driver ID change needed.

### ICP-20100 baro: KNOWN ISSUE (pending RIIC migration)
Both ICP-20100 are present and ACK their I2C address (verified with
`i2cdetect -b 7` → 0x63 + 0x64), but every register read returns `0x00`
(`DEVICE_ID` and `VERSION` both 0x00) at **both** 400 kHz and 100 kHz — the only
two rates e²studio offers. The SCI_B *simple* I2C master cannot read these parts
(data-phase clock-stretch class — the same reason the IST8310 is disabled on this
bus). BMM150 works because it does not clock-stretch. This FSP tree ships only
`r_sci_b_i2c` (no dedicated RIIC driver). **Fix path:** migrate the I2C bus
(baro + mag + INA228/PM03D) to the RIIC peripheral, which honours clock stretching.
The `icp201xx` starts are left in `rcS` (guarded with `?`) so they auto-start once
the I2C path is fixed.

## Debug UART console
`rzv_debug_console.c` opens `g_uart_debug_tx` (SCI_B ch0, **TXD0 = pin P50**,
115200 8N1) and mirrors PX4 stdout/stderr (fd 1/2 in `syscalls.c` via the weak
`rzv_console_aux_write` hook). Read on the host at `/dev/ttyUSB0 @ 115200 8N1`
(TX-only; no shell input).

Debug TX originally borrowed P52 (the GPS M10 "Safety Switch" line), conflicting
with that function during bring-up. Since all three IMUs now run polled (`-P`
in config.txt, no hardware DRDY), P50 — the former ICM-45688 IMU#1 DRDY pin —
was free, and debug TX moved there (2026-07-03). P52 is back to
`GPS_SAFETY_SWITCH` full-time; no more pin-borrow conflict.

How to read logs:
```
stty -F /dev/ttyUSB0 115200 cs8 -cstopb -parenb -crtscts raw
cat /dev/ttyUSB0          # or: picocom -b 115200 /dev/ttyUSB0
```
