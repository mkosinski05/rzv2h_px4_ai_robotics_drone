# Firmware B1 — drone `src/freertos_posix` → consume platform `freertos-port` (plan, v2 post-codex)

> **STATUS: codex APPROVED v2 (2026-06-08).** Locked implementation decisions:
> 1. **Mutex**: guard-OFF keeps current platform behavior verbatim (incl. legacy `vPortFree`/EAGAIN — do
>    NOT activate it for non-PX4 via the refactor). guard-ON uses drone PX4 behavior: `xCreated` capture,
>    diag, lazy-init failure `return EINVAL` (not `configASSERT`), and `pthread_mutex_init` failure
>    `*pxMutex = FREERTOS_POSIX_MUTEX_INITIALIZER` (static reset — `pthread_mutex_t` is caller-owned storage,
>    so reset is correct, NOT `vPortFree`). Keep platform null-guards unconditional.
> 2. **Headers**: forward-port guarded into platform; product-local residue is last resort only.
>    `sys/file.h` may be a NEW platform file, included from `fcntl.h` ONLY under the PX4 guard.
> 3. **`freertos_posix_minimal`**: REWIRE manually to the 3 platform sources + platform `-I` (do NOT attach
>    the full helper — that would pull 10 sources and change the link surface). Top-level ELF uses the helper
>    (10 src). Both sites MUST use the same platform `pthread_mutex.c`.
> 4. **Config move**: `src/px4_freertos/FreeRTOSCustomConfig.h`. Update all 4 force-includes + the px4
>    forwarder to the new path; `visibility.h __has_include` stays fine (no cycle).
> 5. **Host guard** must inspect BOTH the top-level compile DB/link map AND the PX4 external build
>    (`px4/build/rzv/...`) — the 2nd compile site is in the PX4 build. Fail on any object/source from
>    `src/freertos_posix/source`, any `FreeRTOS_POSIX_unistd.c`, or a POSIX TU not resolving to platform.
> 6. No extra runtime metric beyond `.141` CR8 boot + PX4 liveness + agent reconnect + `/fmu/out/vehicle_status`.
>    Rollback = revert pin/CMake + `.prev` binaries.


## Why
The drone (`rzv2h_drone_px4-private`) carries an in-repo FreeRTOS+POSIX shim at `src/freertos_posix/`. The
platform owns the canonical shim at `freertos-port/` (v1.1.0, consumed via `rzv2h_attach_freertos_posix()`).
This is **real, PX4-load-bearing de-dup** (not the cosmetic firmware-tree normalization Option B descoped),
so it is runtime-sensitive and requires a **real CR8 boot board gate**. WL is NOT a precedent — its shim was
dead code (deleted; `check-cr8-no-posix-shim.sh` blocks re-adding). The platform helper has **zero active
consumers today**; the drone is the first.

> **Codex review #1 → REQUEST-CHANGES (4 blockers, all verified against the repo).** This v2 incorporates
> them. The headline correction: this is a **two-way union** of the drone and platform shims (each has code
> the other lacks), spanning the **px4 submodule fork** (two compile sites + include dirs + a config
> forwarder), NOT a one-directional forward-port of one file in the top-level CMakeLists.

## Measured blast radius (verified)

### Sources — 10/11 `.c` byte-identical; `pthread_mutex.c` is a TWO-WAY divergence
Identical: clock (already carries the `#if __PX4_FREERTOS` `time_port_shim.h` path), mqueue, pthread,
pthread_barrier, pthread_cond, sched, semaphore, timer, utils.

`FreeRTOS_POSIX_pthread_mutex.c` diverges **in both directions** (verified from the full diff):
- **DRONE-only** (must be added to platform, `#if __PX4_FREERTOS`-guarded): `prvReportMutexInitFailure()`
  stderr diagnostics; `xCreated` success-capture before `xIsInitialized = pdTRUE`; in `pthread_mutex_init`
  on failure `*pxMutex = FREERTOS_POSIX_MUTEX_INITIALIZER` (static reset) + diag; in
  `pthread_mutex_timedlock` a graceful `if (xIsInitialized != pdTRUE) return EINVAL;` that REPLACES the
  platform's `configASSERT(...)` ("do not crash the flight stack on lazy-init failure"); `extern
  FreeRTOS_GetActiveIRQ()` (provided by drone `src/runtime/hal_entry.c` + platform `bridge/runtime/hal_entry.c`).
- **PLATFORM-only** (must be KEPT, unconditional — the drone currently lacks these): null-guards
  `if (pxMutex == NULL) return EINVAL;` in `pthread_mutex_destroy`; `if (pxAttr == NULL || type == NULL)`
  in `pthread_mutexattr_gettype`; `if (attr == NULL)` / `if (pxAttr == NULL)` in the attr destroy/init;
  `vPortFree(pxMutex)` + EAGAIN on dynamic init failure.

**Acceptance test (corrected): a UNION semantic baseline, not "byte-identical-after-preprocessing."**
- Guard OFF (`__PX4_FREERTOS` undefined): the file must be **behaviorally equivalent to the platform's
  current `pthread_mutex.c`** — keeps all platform null-guards, `vPortFree`/EAGAIN, and the `configASSERT`
  in timedlock. WL/non-PX4 consumers see no change.
- Guard ON: platform null-guards REMAIN; PLUS the drone's `xCreated`/static-reset/diagnostic for lazy init
  and `pthread_mutex_init`; AND the timedlock `configASSERT` is replaced by the graceful `return EINVAL`.
- The drone's compiled behavior under `-D__PX4_FREERTOS` must match its current file for every path it
  exercises (graceful-no-crash + diag), while GAINING the platform null-guards (strict hardening, safe).
- Record every intentional delta in `VERSION` + `expected-diff.txt` (the current text claims the opposite
  direction — it's the WL lineage and must be rewritten).

### Headers — LIVE and divergent (the v1 "likely dead" was WRONG)
Drone `include/FreeRTOS_POSIX/` differs from platform on **fcntl.h, signal.h, sys/ioctl.h, sys/types.h,
unistd.h** (only `time.h` is identical), plus drone-only `sys/file.h`, `sys/stat.h`. These are **actively
included by PX4**: `<FreeRTOS_POSIX/fcntl.h>` (uxrce_dds_client.cpp, SPI.hpp), `unistd.h` + `time.h`
(openamp_transport.cpp, uart_openamp_backend.c, uxrce_dds_client.cpp), etc. Drone `fcntl.h` adds
`struct flock`, `F_*`, an inline `fcntl()` stub. If the drone consumed the platform include tree as-is,
these PX4-needed symbols would be **missing → build fail.**

**Fix:** PR1 forward-ports the PX4 header additions into the platform headers under `#if defined(__PX4_FREERTOS)`
(min set: `fcntl.h` + `sys/file.h` `struct flock`/`F_*`/`fcntl()`; `signal.h`; `sys/ioctl.h` `extern "C"`;
`unistd.h`; `sys/types.h` incl. `pthread_key_t` if drone adds it). Acceptance, per header: guard-OFF
byte-identical to platform's current header (WL-safe); guard-ON provides everything the drone's current
header does. Any addition that genuinely cannot be guarded cleanly stays as a **minimal product-local
header residue** (NOT pushed to platform) — de-dup stays as clean as the headers allow, documented.

### CMake/consumer map — COMPLETE (incl. the px4 submodule; two compile sites)
Top-level `CMakeLists.txt` (superproject):
- force-include config `:17,479,653`; `FREERTOS_POSIX_ROOT :289`; two firmware source-list groups
  `:373-382` and `:395-404` (10 files each, omit `unistd.c`); shim `-I` dirs `:460-465` and `:571-576`.

px4 submodule fork (`px4/`, hidden from superproject git-grep — the A lesson):
- `boards/renesas/rzv/cmake/link_libraries.cmake`: **`freertos_posix_minimal` STATIC lib** built from 3 local
  shim sources (`pthread_mutex.c`, `sched.c`, `utils.c`) `:38-41` + its `-I` `:45-47`, **linked into `px4`**
  (`target_link_libraries(px4 PRIVATE freertos_kernel freertos_posix_minimal) :62`). ⇒ the shim compiles at
  TWO sites; `pthread_mutex.c` is in both.
- `boards/renesas/rzv/cmake/init.cmake`: shim `-I` dirs `:37-42` + force-include config `:121`.
- `boards/renesas/rzv/src/hal/drivers/CMakeLists.txt`: shim `-I` dirs `:59-64`.
- `src/include/FreeRTOSCustomConfig.h:4`: `#include "../../../src/freertos_posix/FreeRTOSCustomConfig.h"`
  (hard relative path forwarder; `visibility.h:45` `__has_include`s the config).

### `unistd.c` deliberately omitted (confirmed) — needs a fail-closed helper exclude
Both firmware source groups list 10/11, omitting `FreeRTOS_POSIX_unistd.c`. The shim's `unistd.c` defines
`sleep`/`usleep`; the drone's PX4 board shim provides its own (`posix_shim.cpp:158`, `time_port_shim.cpp:228`
weak `sleep`; `posix_shim.h:27` "causes redefinition issues"). Note `freertos_posix_minimal` already omits
`unistd.c` too (only 3 files). The helper adds all 11 → duplicate-symbol break.

### Stays product-local
FreeRTOS kernel, FSP CR8 port, `FreeRTOSConfig.h`; PX4 glue (`time_port_shim.{h,cpp}`, `posix_shim*.cpp`,
`posix_ioctl_stub.c`, `posix_fs_stubs.c`, `sys_stub.c`, `syscalls.c`); `FreeRTOSCustomConfig.h` (but it MUST
move out of the deleted dir — see Blocker 4 fix).

## Platform-side changes (PR1, merges first — inert for all current consumers)
1. **Merge `pthread_mutex.c` to the union baseline** above (keep platform null-guards unconditional; add
   drone PX4 diag + graceful-no-crash + static-reset under `#if __PX4_FREERTOS`).
2. **Forward-port the PX4 header additions** (fcntl/sys/file, signal, sys/ioctl, unistd, sys/types) under
   `#if __PX4_FREERTOS`; guard-OFF byte-identical to current platform headers.
3. **Helper `EXCLUDE_SOURCES`, fail-closed**: `rzv2h_attach_freertos_posix(<tgt> [EXCLUDE_SOURCES <basename>...])`
   — each excluded basename must match exactly one source in the set (else FATAL_ERROR); allowlist
   `FreeRTOS_POSIX_unistd.c` as the supported exception (reject arbitrary excludes). Default = all-11 (WL-safe).
4. **Add `include/FreeRTOS_POSIX` to the helper `-I` set**, in the drone's existing order (faithful superset;
   safe — `portable/include` still wins first).
5. Bump `VERSION` (MINOR), rewrite `expected-diff.txt`/README to record the PX4 deltas as now-in-core
   (current text is the inverted WL claim). Decide drift-gate posture for the drone-transition window.

## Drone-side changes (PR2 — spans superproject + px4 fork + pin bumps; both compile sites)
- Superproject `CMakeLists.txt`: `include()` the helper; `rzv2h_attach_freertos_posix(<elf> EXCLUDE_SOURCES
  FreeRTOS_POSIX_unistd.c)` for BOTH firmware groups; drop the `${FREERTOS_POSIX_ROOT}/source/*.c` lists +
  shim `-I` dirs. Keep PX4 glue.
- px4 fork `link_libraries.cmake`: rewire `freertos_posix_minimal` to pull its 3 sources + `-I` from the
  platform (or attach the helper to that target with the same EXCLUDE) — must consume the SAME platform
  copies as the firmware ELF (no split-brain mutex.c).
- px4 fork `init.cmake` + `hal/drivers/CMakeLists.txt`: repoint shim `-I` dirs at the platform.
- **Blocker 4 — move the config FIRST:** relocate `FreeRTOSCustomConfig.h` out of `src/freertos_posix/`
  (e.g. `src/px4_freertos/FreeRTOSCustomConfig.h`); update all force-includes (superproject `:17,479,653`;
  px4 `init.cmake:121`) and the px4 forwarder `src/include/FreeRTOSCustomConfig.h:4`. Do this in PR2 so PR3
  can delete the dir cleanly.
- Keep `src/freertos_posix/` on disk (uncompiled fallback) until the board gate passes.
- **Host guard BEFORE deploy** (codex): from `compile_commands.json`/link map, prove (a) no compiled object
  originates from `src/freertos_posix/source`, (b) `FreeRTOS_POSIX_unistd.c` is not pulled, (c) every POSIX
  shim TU resolves to `src/rzv2h-platform/freertos-port/posix-shim`. Plus a tracked-file gate:
  `rg 'src/freertos_posix|FREERTOS_POSIX_ROOT'` returns only intentional historical-doc hits.

## Migration sequence (lockstep, board-gated — REAL CR8 boot)
1. **Platform PR1** (mutex union + headers + helper EXCLUDE/`-I` + VERSION/docs). Merge; note pin. Inert for WL/existing.
2. **Drone PR2** (config move + both compile sites rewired in superproject & px4 fork + pin bump). px4 fork
   commit + drone pin bump (multi-repo, like A). `./compile.sh build` → host guard passes. Then **.141 gate**:
   backup `/boot/cr8_data/*.bin`→`.prev`; deploy-cr8 + reboot; CR8 boots; agent reconnects; `/fmu/out/vehicle_status`
   live (≥1 Hz, ~51 `/fmu`); PX4 commander/ekf2/mavlink/uxrce alive; props OFF. Rollback = `.prev` + revert pins.
3. **Drone PR3** (B4 cleanup): `git rm -r src/freertos_posix`; retire `FREERTOS_POSIX_ROOT`. After gate passes.
4. WL: nothing (already shim-free).

## Open questions for codex (v2 re-review)
1. Is the **union semantic baseline** for `pthread_mutex.c` (platform null-guards unconditional + drone PX4
   diag/graceful-no-crash/static-reset under guard; timedlock `configASSERT`→`return EINVAL` only under guard)
   the right reconciliation? Is the dynamic `vPortFree`/EAGAIN vs static `*pxMutex = INITIALIZER` failure path
   correctly handled (does the drone path only run for static init)?
2. **Headers**: is `#if __PX4_FREERTOS`-guarded forward-port the right shape, or is a thin product-local
   header residue cleaner for some (fcntl/sys/file with `struct flock`)? Which additions truly can't be guarded?
3. **`freertos_posix_minimal`**: rewire to platform sources, or attach the helper to that px4 target? Either
   way confirm both compile sites use the SAME platform `pthread_mutex.c` (no ODR/split-brain).
4. **Config move** target/path (`src/px4_freertos/` vs `src/config/`) + the px4 forwarder + `visibility.h`
   `__has_include` interplay — anything fragile?
5. **Host guard + board gate**: sufficient? Confirm NOT a one-way door (revert pins/CMake + `.prev`). Any
   second runtime metric to exercise (mutex-init-failure diag path, RTT)?
6. Any consumer still missed (CI, deploy scripts, e2studio `.cproject` object entries, other submodule refs)?
