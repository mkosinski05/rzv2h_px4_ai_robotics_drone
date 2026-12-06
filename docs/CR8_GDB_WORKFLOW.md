# CR8 Build and GDB Workflow

This workflow builds the PX4 CR8 firmware, downloads the ELF to the RZ/V2H
Cortex-R8 over J-Link, and leaves the target halted in an interactive GDB
session.

## Safety and prerequisites

- Remove all propellers before connecting a debugger or running the firmware.
- Do not resume the CR8 while the vehicle is connected to actuators or otherwise
  able to move.
- The GDB task resets and halts the CR8, then downloads the ELF. It deliberately
  does **not** continue execution. Continue only when it is safe to run firmware.
- Install the ARM GNU toolchain 13.3 at
  `/opt/toolchains/gcc_arm/13_3-Rel1` and SEGGER J-Link at
  `/opt/SEGGER/JLink`.
- Ensure the J-Link probe is connected. The tasks below select USB serial
  `51026822`; change `USB=51026822` in `.vscode/tasks.json` if your probe has a
  different serial number.
- VS Code needs the Cortex-Debug extension for the optional F5 workflow.
  The task-based workflow uses `gdb-multiarch`.

## Build from VS Code

1. Open **Terminal → Run Task…**.
2. Select **Build** to build the CR8 in the `Debug` build type. The task sets
   `TOOLCHAIN_BASE_PATH`, adds the ARM utilities to `PATH`, and skips the CA55
   agent build.
3. Wait for `compile.sh` to finish successfully. It runs the memory-layout and
   firmware artifact gates.

Use **Rebuild** if changing branches or after a major build-configuration
change. It wipes and recreates the CR8 build outputs.

The equivalent shell commands from the repository root are:

```bash
export TOOLCHAIN_BASE_PATH=/opt/toolchains/gcc_arm/13_3-Rel1
export PATH="$TOOLCHAIN_BASE_PATH/arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi/bin:$PATH"
export RZV_SKIP_CA55_AGENT=ON
export CMAKE_BUILD_TYPE=Debug
export NINJA_JOBS=4
./compile.sh build
```

The ELF used for debugging is `Debug/rzv2h_px4_freertos.elf`. The deployable
CR8 binaries are generated alongside it.

## Download and open GDB

1. Select **Terminal → Run Task… → CR8: GDB Reset, Halt, and Load ELF**.
2. The task builds first, starts J-Link GDB Server, connects `gdb-multiarch`,
   resets and halts the CR8, and downloads the ELF.
3. GDB stays open in the terminal at its prompt. The target remains halted.

At the GDB prompt, set breakpoints before resuming. For example:

```gdb
break bno055_main
break BNO055::probe()
continue
```

Use `bt`, `info registers`, `print`, and `x` to inspect state after a breakpoint.
Keep GDB attached while you need the target halted at a breakpoint. In this
setup, disconnecting GDB can let the target resume; do not assume `detach` or
`quit` keeps it halted. Stop the J-Link server by interrupting its task terminal
with Ctrl+C after handling the target state.

The standalone **CR8: Start J-Link GDB Server** task is available if you want to
connect another GDB client manually. It uses TCP port `2331`.

## F5 alternative

The existing **cortex-debug (rzv2h-cr8)** launch configuration also resets,
halts, and loads `Debug/rzv2h_px4_freertos.elf`. It intentionally omits
`continue`; press the debugger's Continue button only when it is safe to execute
the firmware.

## Troubleshooting

- If J-Link cannot connect, check USB probe selection, target power, and that
  another process is not already using the probe or GDB port.
- If `gdb-multiarch` is missing, install or expose it on `PATH`.
- If the build cannot find `arm-none-eabi-nm` or `arm-none-eabi-objcopy`, check
  that the ARM toolchain `bin` directory is present in `PATH`.
- To verify the exact artifact downloaded, compare the ELF's build timestamp
  and symbols with the current source, or rebuild and rerun the GDB task.
