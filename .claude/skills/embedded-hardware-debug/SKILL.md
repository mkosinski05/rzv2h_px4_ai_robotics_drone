---
name: embedded-hardware-debug
description: Interact with embedded target hardware over SSH, UART serial (/dev/ttyUSB1), and SEGGER J-Link RTT to run commands, monitor boot logs, send U-Boot/shell inputs, and inspect firmware output. Use when debugging boards, reading serial consoles, or checking J-Link RTT logs.
---

# Embedded Hardware Debugging & Target Access

Use this workflow when interacting with target boards via **SSH**, **`/dev/ttyUSB1` (Serial MCP)**, or **J-Link RTT (J-Link MCP)**.

## Golden Rules (Preventing Agent Hangs)
1. **Never use blocking shell commands** such as `cat /dev/ttyUSB1`, `screen`, `minicom`, or `JLinkRTTViewer` via the Bash tool. Always use the registered `serial` and `j-link` MCP tools.
2. **Always close or disconnect** serial ports and J-Link RTT sessions when finished so external tools (VS Code, `minicom`, `JLinkRTTViewer`) are not locked out.
3. **Never run interactive SSH shells** (`ssh user@host` with no command). Always pass non-interactive commands with a timeout.

---

## 1. UART Serial Console (`/dev/ttyUSB1`)
Use the `serial` MCP server for U-Boot, Linux boot logs, and serial CLI interaction.

* **Connection Steps:**
  1. List available ports to confirm `/dev/ttyUSB1` is present.
  2. Open `/dev/ttyUSB1` at the target baud rate (default: `115200`, `8N1`, no flow control unless specified).
  3. Read existing buffered output before sending commands to check current state (e.g., U-Boot prompt `=>` vs. Linux login/shell).
* **Sending Commands:**
  * Append `\r\n` (or `\n` for Linux shells) when writing commands.
  * Wait briefly (`0.5s–2s` depending on command) and read the buffer to verify output.
  * For U-Boot interruption: send spaces or `Ctrl+C` (`\x03`) immediately after a board reset if prompted to stop autoboot.
* **Cleanup:** Explicitly close `/dev/ttyUSB1` after completing the task.

---

## 2. SEGGER J-Link RTT
Use the `j-link` MCP server instead of the `JLinkRTTViewer` GUI to read real-time firmware logs or send RTT terminal input.

* **Workflow:**
  1. Connect to the target MCU via SWD/JTAG (ensure `JLINK_DEVICE` matches the target chip).
  2. Start RTT and read channel `0` (default terminal output).
  3. If firmware appears hung, check halt/fault status or trigger a target reset before re-reading RTT buffers.
  4. Disconnect the J-Link session when finished to release the USB debug probe.

---

## 3. Target SSH Access
Use the Bash tool with non-interactive SSH flags for target Linux systems over Ethernet/USB-RNDIS.

* **Command Pattern:**
  ```bash
  ssh -o BatchMode=yes -o ConnectTimeout=5 <host-or-alias> "<command>"
  ```
* **Guidelines:**
  * Prefer host aliases defined in `~/.ssh/config`.
  * For long-running logs on the target, bound the output (e.g., `dmesg | tail -n 50` or `journalctl -n 50 --no-pager`) rather than streaming indefinitely (`-f`).
  * If SSH fails to connect, check `/dev/ttyUSB1` first to verify network interface state (`ip a`) or whether the board is stuck in U-Boot/kernel panic.

---

## Troubleshooting Checklist
* **Permission denied on `/dev/ttyUSB1`:** Verify the host user is in the `dialout` group (`groups | grep dialout`) and the USB-UART adapter wasn't re-enumerated to `/dev/ttyUSB0` or `/dev/ttyUSB2`.
* **J-Link probe busy / cannot connect:** Another process (`JLinkGDBServer`, `JLinkRTTViewer`, or VS Code Cortex-Debug) holds the probe; ask the user to close it before retrying.
* **Garbled serial text:** Re-open `/dev/ttyUSB1` with the correct baud rate (common rates: `115200`, `921600`, `57600`, `9600`).
