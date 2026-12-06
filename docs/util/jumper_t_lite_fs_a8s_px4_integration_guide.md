# Jumper T-Lite & FlySky FS-A8S Receiver Setup (PX4 / RZ/V2H RDK)

This guide documents the complete hardware wiring, SBUS signal inversion circuit, radio binding procedure, protocol definitions, and troubleshooting steps for connecting a **Jumper T-Lite (JP4IN1)** transmitter and **FlySky FS-A8S** receiver to an **RZ/V2H RDK** running **PX4**.

---

## 1. Protocol Definitions: iBUS vs. SBUS & UART Relationship

Both **iBUS** and **SBUS** are single-wire serial communication protocols used to transmit multi-channel RC commands from a receiver to a flight controller's UART `RX` pin, but they differ in logic polarity, baud rate, and framing:

| Feature                       | FlySky iBUS                                                            | Futaba / FrSky SBUS                                                |
| :---------------------------- | :--------------------------------------------------------------------- | :----------------------------------------------------------------- |
| **UART Logic Polarity**       | **Standard (Non-Inverted)** — Idle HIGH (`3.3V`), Start bit LOW (`0V`) | **Inverted** — Idle LOW (`0V`), Start bit HIGH (`3.3V`)            |
| **Baud Rate**                 | `115200` bps                                                           | `100000` bps (`100 kbps`)                                          |
| **UART Frame Format**         | `8N1` (8 data bits, No parity, 1 stop bit)                             | `8E2` (8 data bits, **Even parity**, 2 stop bits)                  |
| **Channel Capacity**          | Up to 14 channels                                                      | 16 proportional channels + 2 digital channels                      |
| **Hardware Inverter Needed?** | **No** (connects directly to standard 3.3V UART `RX`)                  | **Yes** (requires a hardware inverter before a standard UART `RX`) |

### Why SBUS Requires a Hardware Inverter on RZ/V2H
Standard Linux/RTOS SoC UART peripherals (such as those on the Renesas RZ/V2H RDK) expect idle-HIGH TTL serial signals (`3.3V` idle). Because SBUS outputs an **inverted** idle-LOW waveform, feeding it directly into a standard UART `RX` pin results in framing errors and unreadable garbage bytes. A single-transistor inverter restores standard idle-HIGH TTL polarity at `3.3V` so PX4's `rc_input` driver can parse the `100000 8E2` frames cleanly.

---

## 2. FS-A8S Hardware Connections & SBUS Inverter Schematic

### FS-A8S Pinout
The 3-pin JST connector on the FlySky FS-A8S uses the following wire color code:
* **Red (`+`):** `4.0V – 8.4V` DC Power Input (typically `5V` from flight controller/RDK rail)
* **Black (`-`):** Ground (`GND`)
* **White (`S`):** Serial Signal Output (`iBUS` by default, switchable to `SBUS` or `PPM`)

### Signal Inverter Schematic (2N7000 N-Channel MOSFET)
Use a common **2N7000** N-Channel MOSFET (or **2N4403** PNP / **2N3904** NPN BJT with base resistor) to invert the `3.3V` SBUS signal and level-match it to the RZ/V2H `3.3V` UART domain:

```text
  FlySky FS-A8S                                         RZ/V2H RDK (3.3V UART)
 +---------------+                                     +----------------------+
 |               |                                     |                      |
 |  Red (+5V)  --+------------------------------------>|  +5V Power Supply    |
 |               |                                     |                      |
 |  Black (GND) -+--------------------+--------------->|  GND                 |
 |               |                    |                |                      |
 |               |                    |    +3.3V (RDK) |                      |
 |               |                    |      |         |                      |
 |               |                    |     [R1] 10k   |                      |
 |               |                    |      |         |                      |
 |  White (S)  --+-----[R2] 1k---+    |      +-------->|  UART RX (3.3V TTL)  |
 | (Inverted     |               |    |      |         |                      |
 |  SBUS Out)    |               |    |    |/ Drain    |                      |
 +---------------+               +----+----|  2N7000   |                      |
                                      |    |\ Source   |                      |
                                     [R3]    |         |                      |
                                     100k    |         |                      |
                                      |      |         |                      |
                                     GND    GND        +----------------------+
```

* **`R1` ($10\text{ k}\Omega$):** Pull-up resistor to the RZ/V2H `3.3V` rail (sets idle-HIGH UART state when MOSFET is off).
* **`R2` ($1\text{ k}\Omega$):** Gate series protection resistor.
* **`R3` ($100\text{ k}\Omega$):** Gate pull-down resistor (ensures MOSFET stays off if receiver is disconnected).

---

## 3. Jumper T-Lite Menu Navigation & Radio Binding

### Step A: Configure OpenTX Internal RF Module
1. Power on the Jumper T-Lite and press the **`MDL`** button to enter the Model menu.
2. Press **`PAGE`** once to open **Page 2: `MODEL SETUP`**.
3. Scroll down to the **`Internal RF`** section and configure:
   * **Mode:** `MULTI`
   * **Type:** `FlSky2A` *(AFHDS 2A protocol — do not use legacy `FlySky`)*
   * **Subtype:** `PWM, SBUS` *(or `PPM, SBUS`)*
   * **Module Status:** Verify it displays a firmware version (e.g., `V1.3.x.x AETR`).

### Step B: Bind the FS-A8S Receiver
1. **Put the FS-A8S into Bind Mode:**
   * Press and **hold** the small tactile **Bind button** on the FS-A8S *before* applying power.
   * Plug in `5V` power (Red/Black wires), wait ~1 second until the red LED starts **flashing rapidly** (~3–4 Hz), then release the button.
2. **Initiate Bind on the T-Lite:**
   * Keep the T-Lite antenna **1 to 3 feet away** from the receiver to avoid near-field RF saturation.
   * In **`MODEL SETUP` $\rightarrow$ `Internal RF`**, scroll to **`Receiver 00 [Bnd] [Rng]`**, highlight **`[Bnd]`**, and press **`ENT`** (the radio will chime/beep periodically).
   * Watch the FS-A8S LED: within 1–2 seconds, the rapid flash will slow down to a **steady 1-second blink**.
3. **Complete & Verify Link:**
   * Press **`ENT`** or **`RTN`** on the T-Lite to exit bind mode.
   * Unplug `5V` power from the FS-A8S and plug it back in normally (without holding the button).
   * The FS-A8S red LED will turn **solid red**, confirming an active bound link.

### Step C: Switch FS-A8S Output from iBUS to SBUS
By default, the FS-A8S outputs **iBUS** even when bound with an SBUS subtype. Switch it to **SBUS**:
1. Ensure the T-Lite is **powered ON** and the FS-A8S LED is **solid red**.
2. Press and hold the **Bind button** on the FS-A8S for **2 full seconds**, then release.
3. Confirm the LED blinks **2 times per pause** (`blink-blink ... pause ... blink-blink`), indicating **SBUS mode**. *(This setting is saved across power cycles.)*

---

## 4. FS-A8S LED Flashing Patterns Reference

| LED Pattern | Meaning | Action Required |
| :--- | :--- | :--- |
| **Rapid Flash** (~3–4 blinks/sec) | Receiver is in **Bind Mode** waiting for transmitter packet. | Trigger `[Bnd]` on the Jumper T-Lite. |
| **Slow Blink** (~1 blink/sec) | Bind handshake succeeded; awaiting power cycle. | Exit `[Bnd]` on T-Lite and power-cycle the FS-A8S. |
| **Solid Red** | Bound and actively receiving AFHDS 2A frames from transmitter. | Ready for operation (verify output mode below). |
| **1 Flash + Pause** (when holding Bind 2s) | Output mode toggled to **iBUS** (`115200 8N1`, non-inverted). | Hold Bind for 2s again if you need SBUS. |
| **2 Flashes + Pause** (when holding Bind 2s) | Output mode toggled to **SBUS** (`100000 8E2`, inverted). | Correct mode for hardware SBUS inverter + PX4. |
| **Off / Dim** | No `5V` power or reversed polarity on Red/Black leads. | Check `5V` and `GND` connections immediately. |

---

## 5. PX4 Verification (`nsh` Console)

Once wired through the inverter into the RZ/V2H UART `RX` pin, open the PX4 `nsh` shell and verify live SBUS channel decoding:

```bash
# Confirm RC driver is running and receiving frames
rc_input status

# Stream live decoded RC channel values (move sticks to verify values[0..7])
listener input_rc
```

Look for `rc_lost: false` and smooth stick updates across `values[0]` through `values[7]`.

---

## 6. Troubleshooting Guide

### 1. `Module Status: No Telemetry` & `[Bnd]` Chimes Without Binding
* **Cause:** The internal JP4IN1 RF daughterboard inside the Jumper T-Lite is loose/unseated from its pin header (or the unit is a CC2500-only hardware variant lacking the A7105 FlySky transceiver chip).
* **Fix:** Power off the T-Lite, remove the 18650 battery, unscrew the 4 rear housing screws, and firmly **reseat the internal RF daughterboard** onto its header. Secure it with a small strip of Kapton tape or a dab of hot glue to prevent vibration from unseating it again. Once seated, `Module Status` will display its firmware version (e.g., `V1.3.x.x AETR`).

### 2. `fwupdate error: NoSync` When Flashing Multi-Module Firmware
* **Cause:** Either the internal RF board is unseated/disconnected from the mainboard serial lines, or the board lacks a factory serial bootloader.
* **Fix:** Reseat the internal RF module first. Do not attempt to flash `stm-opentx-noinv.bin` (which is for external/full OpenTX builds) onto the internal RF module.

### 3. `SD Card Warning: Expected ver: 2.3v0035` on Boot
* **Cause:** The version string in `opentx.sdcard.version` on the root of the microSD card does not match the OpenTX firmware build revision.
* **Fix:** Harmless UI asset warning. Press any key to skip, or edit `opentx.sdcard.version` on the SD card root so its contents read `2.3v0035`.

### 4. Bound (Solid Red LED), But PX4 Receives No RC Channels
* **Cause 1 (Wrong Output Protocol):** FS-A8S is still in default **iBUS** mode instead of **SBUS**.
  * **Fix:** With radio on and LED solid red, hold the FS-A8S bind button for **2 seconds** until the LED flashes **twice per pause**.
* **Cause 2 (Missing or Unpowered Inverter):** SBUS is inverted logic; connecting it directly to the RZ/V2H UART without the 2N7000 inverter—or forgetting the `3.3V` pull-up resistor (`R1`)—prevents UART framing.
  * **Fix:** Verify `3.3V` is present at the Drain of the 2N7000 when idle and that `GND` is shared between the FS-A8S, inverter, and RZ/V2H RDK.