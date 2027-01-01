# freertos-port — shared FreeRTOS+POSIX shim (Cortex-R8 products)

Standalone, consumable POSIX shim shared by RZ/V2H CR8 firmwares (WL, drone, …). As of
v1.1.0 it is self-contained: a product can compile the shim from here without keeping its
own copy.

## What this package owns (and what it does NOT)

| Owned here (`freertos-port/`) | Product-local (NOT here) |
|---|---|
| `posix-shim/*.c` — FreeRTOS+POSIX wrapper implementations | FreeRTOS **kernel** (`rzv/aws/FreeRTOS/Source`) |
| `include/` — POSIX API headers (`FreeRTOS_POSIX.h`, `FreeRTOS_POSIX/*`, `private/*`, `portable/FreeRTOS_POSIX_portable_default.h`) | FSP Cortex-R8 port (`rzv/fsp/src/rm_freertos_port/cr`) |
| `portable/` — RZ/V active portable wrapper (`FreeRTOS_POSIX_portable.h` + `portable/include/*`) | `FreeRTOSConfig.h` (per-project, e2studio-generated) |

The shim depends on the product's FreeRTOS kernel + `FreeRTOSConfig.h` at compile time — that
is why consumption is a **function that attaches to the product target** (so the shim compiles
in the product's include context), not a prebuilt static lib.

### PX4 products (drone) — extra contract

`posix-shim/FreeRTOS_POSIX_clock.c` has a `#if defined(__PX4_FREERTOS)` path that
`#include "time_port_shim.h"` and calls `px4_port_clock_gettime()`. That header + impl are
**PX4 board glue** and are intentionally **product-local** (e.g. drone
`px4/boards/renesas/rzv/src/shim/px4/time_port_shim.{h,cpp}`) — the platform does not carry
PX4-specific board code. **Contract:** a product that defines `__PX4_FREERTOS` MUST provide
`time_port_shim.h` (with `px4_port_clock_gettime`) on its include path. **Non-PX4 products
(e.g. WL) do not define `__PX4_FREERTOS`, so this path compiles out** and the shim is fully
self-contained for them.

As of **1.2.0** more PX4 surface lives in core, all under `#if defined(__PX4_FREERTOS)` so the
non-PX4 projection is byte-for-byte unchanged: `pthread_mutex.c` diagnostics + do-not-crash
lazy-init, and POSIX header stubs (`fcntl.h` `fcntl()` + `sys/file.h` `struct flock`,
`signal.h` `sigaction`, `sys/ioctl.h`, `sys/types.h` `pthread_key_t`, `unistd.h`
`symlink/getcwd/chdir/getpid`). A PX4 product still supplies `FreeRTOS_GetActiveIRQ` (the mutex
diag's `extern`) on its link surface — drone provides it in `src/runtime/hal_entry.c`.

## How to consume (CMake)

```cmake
include(${RZV2H_PLATFORM_DIR}/freertos-port/freertos-port.cmake)
rzv2h_attach_freertos_posix(my_firmware.elf)   # adds posix-shim/*.c + the include dirs
# product separately provides FreeRTOS kernel sources, FSP CR8 port, FreeRTOSConfig.h include

# PX4 products that supply their own sleep/usleep (board shim) drop the shim's unistd.c
# (fail-closed: only this basename is allowlisted; a typo/stale name is a hard error):
rzv2h_attach_freertos_posix(my_px4_firmware.elf EXCLUDE_SOURCES FreeRTOS_POSIX_unistd.c)
```

Header/type-only consumers (no shim objects) may instead:
```cmake
target_link_libraries(my_target PRIVATE rzv2h::freertos_posix_headers)
```

**Include order is load-bearing** (set by the helper): `portable/include` → `portable` →
`include` → `include/portable` → `include/private`, so the RZ/V portable wrappers win over
newlib/system headers. `include/FreeRTOS_POSIX` is deliberately NOT a direct `-I` (shim headers
are reached via the `FreeRTOS_POSIX/` prefix through `include/`); adding it would let the shim's
minimal `sys/ioctl.h` shadow a product's own `<sys/ioctl.h>` (e.g. PX4's `_IOC_*` board header).
Add product-local FreeRTOS/FSP includes yourself (the helper does not).

See `VERSION` for the semantic version + changelog, and `posix-shim/PORTING.md` for the
move-phase guard notes.

**Drift gate status:** the WL byte-diff gate (`tools/freertos-diff.sh` vs WL's
`src/freertos_posix`) is **RETIRED** — WL deleted its local copy (freertos-port unification
Step F) and consumes this package via its git submodule; the submodule gitlink is the guard.
`expected-diff.txt` is now **historical** (the recorded WL-vs-platform baseline, kept for
reference / a future product that carries a local copy — e.g. a separate drone/PX4 evaluation).
