# B2/B3/B4 — CR8 runtime de-dup: products consume platform `bridge/runtime/`

**Status:** proposed, **rev 2** (codex round-1 REQUEST-CHANGES incorporated). Awaiting codex
re-review before execution.
**Discipline:** flight-critical CR8 firmware → design → codex → execute (PR-by-PR) →
board-gate → commit. Drone first (`.141` online); WL later (`.140`).

## Goal

The platform already carries the intended **superset** CR8 runtime under `bridge/runtime/`
(added phase-2). Each product still compiles its own `src/runtime/` copy. Make products
**consume** the platform copies (+ correct CONFIG defines) and **delete** the duplicates —
same cutover shape as B1. Files in scope: `rzv2_rproc.c` (B2) and `syscalls.c` (B3/B4).

## Verified facts (codex round-1 corrections — all confirmed in-tree 2026-06-09)

- **`reset_epoch` is NOT in `rzv2_rproc.c`** (nor in `syscalls.c`). It is the `rsc_table.h`
  tail ABI (`reset_epoch`@0x70, `cr8_reset_ack_epoch`@0x74, ABI-drift-gated, already shared)
  plus a recovery protocol split across the **CA55 agent** (`platform_info.c` agent variant,
  capability `openamp_reset_epoch_recovery`) and the **CR8 side** (`platform_info.c` CR8
  variant — the ack). Today WL's CR8 `platform_info.c` carries the ack and enables recovery;
  drone's does not (`agent_plugin_noop.c`: "its CR8 lacks the reset_epoch tail ABI + ack").
  ⇒ **This is a real source divergence in `platform_info.c`, and convergence is a shared goal
  (drone + WL + future arm/hand), NOT "WL's problem"** (user steer 2026-06-09). BUT it is
  **out of scope for B2/B3/B4** here: the `rzv2_rproc.c` + `syscalls.c` de-dup does not touch
  reset_epoch and is behavior-preserving. The reset_epoch unification (unify `platform_info.c`
  CR8 ack on platform source + converge the recovery flag ON for all products) is entangled
  with the unsolved [[project_b2_warm_reboot_deadlock]] → tracked as a **separate workstream**;
  see "Open concern" below.
- **`CONFIG_RPMSG_LOGGER` lives in `bridge/openamp/OpenAMP_RPMsg_cfg.h:80`** (gates
  `CFG_RPMSG_SVC_NAME2 = "rpmsg-logger-0"`), **not** in `syscalls.c` (0 hits). Earlier doc
  misattributed it. Logger is a separate gate.
- **`CONFIG_PX4_ENABLED`** is derived in `rzv2h_platform_config.h`:
  `#if defined(__PX4_FREERTOS) && !defined(CONFIG_PX4_ENABLED) → #define CONFIG_PX4_ENABLED 1`.
  ⇒ the consumed TU MUST include that header and see `__PX4_FREERTOS`; otherwise the WL/minimal
  path compiles silently (codex P0b).
- **Drone `rzv2_rproc.c` `#ifdef __linux__` blocks are DEAD on CR8.** Drone compile DB:
  `src/runtime/rzv2_rproc.c` is compiled only for `rzv2h_px4_freertos.elf` with `__PX4_FREERTOS`
  set and **`__linux__` undefined** (arm-none-eabi never defines it). No CR8 target compiles
  the `__linux__` branches; no separate CA55 build of this file exists in the DB. ⇒ **drop the
  `__linux__` blocks from scope (do NOT fold into platform)**; the CR8-active code should
  already equal platform's 253-L `rzv2_rproc.c` (== WL).

## Blast radius / integration

Drone `CMakeLists.txt`: `:304 src/runtime/rzv2_rproc.c`, `:413 add_library(rzv2h_px4_freertos_syscalls OBJECT src/runtime/syscalls.c)`, include dirs `:252/:441/:528`, `px4/.../init.cmake:55`. Target `rzv2h_px4_freertos.elf`.

## Mandatory gates (codex P0/P1 rounds 1-2 — symbol-complete, no curated subsets)

1. **syscalls parity (P0a — full surface).** Preprocess BOTH old drone
   `src/runtime/syscalls.c` and platform `bridge/runtime/syscalls.c` with the **exact drone CR8
   flags** (from the compile DB) and require a **reviewed full `-E -P -dD` preprocessed-TU
   diff** (the primary gate — empty/expected-only passes). The object-level check must cover the
   **complete `nm --defined-only` surface of the old drone `syscalls.o`** — i.e. every symbol the
   old object defined (`_open/_read/_write/_close/_lseek/_fstat/_stat/_stat_r/_rename/_rename_r/
   _unlink/_unlink_r/_link/_link_r/_access/_isatty/_kill/_getpid/_exit`, heap/reentrant alloc
   wrappers, `uart_set_rc_serial_mode/uart_reopen_rc_channel`, …) MUST be defined by the consumed
   platform object — NOT a hand-picked list.
2. **PX4-branch-compiled fail-closed (P0b — full undefined set).** Diff the **complete `nm -u`
   undefined-symbol set** of old drone `syscalls.o` vs the consumed platform `syscalls.o`; then
   positive-assert the critical refs are present (`px4_open/px4_read/px4_write/px4_close/
   px4_lseek`, `rzv_remote_fs_*`, UART transport + channel-map helpers, weak `mavlink_shell_*`).
   AND parse the actual compile command to assert `CONFIG_PX4_ENABLED=1` (or `__PX4_FREERTOS`).
   Fail closed if the critical set is absent (would mean the WL/minimal path compiled).
3. **Logger gate (P1a).** Drone CR8 binary `strings`/preprocessed OpenAMP config must contain
   `rpmsg-logger-0` (CONFIG_RPMSG_LOGGER on); WL must NOT unless intended.
4. **reset_epoch behavior-PRESERVED anchor (P1b — concrete).** This PR must not change drone's
   reset behavior (it de-dups `rzv2_rproc.c`+`syscalls.c`, which don't touch reset_epoch).
   Static: the consumed `rzv2_rproc.o`/`syscalls.o` have **no `reset_epoch`/`cr8_reset_ack_epoch`
   refs** (same as baseline). Runtime: the agent's reset-epoch behavior is unchanged vs baseline
   (drone today: recovery OFF, no `[B2] reset_epoch barrier …` lines). NB this is "unchanged",
   NOT "drone is permanently legacy" — converging the recovery ON for all products is the
   separate workstream below.
5. **`rzv2_rproc.c` parity (B2).** Full `-E -P -dD` preprocessed-TU diff of drone
   `src/runtime/rzv2_rproc.c` vs platform `bridge/runtime/rzv2_rproc.c` under drone CR8 flags
   (`__linux__` undefined) must be functionally identical, AND `nm --defined-only` surface of the
   consumed object ⊇ the old drone object's.

## Parity evidence — gate dry-run (2026-06-09, drone `syscalls.c`)

Ran gates 1+2 against the **existing baseline** (old drone `syscalls.c.obj`) by compiling
platform `bridge/runtime/syscalls.c` with the exact drone CR8 flags (`__PX4_FREERTOS=1`, from
`Debug/compile_commands.json`) + the submodule bridge include dirs:

- **Gate 2 PASS:** the platform object's `nm -u` includes ALL critical refs —
  `px4_open/read/write/close/lseek`, `rzv_remote_fs_*`, `rzv_uart_transport_*`,
  `mavlink_shell_*` ⇒ `CONFIG_PX4_ENABLED=1` path compiled.
- **Gate 1 PASS (⊇):** every real symbol the old object defined is defined by the platform
  object (only compiler-internal `.LCn`/`wm4.*` locals differ). 30 funcs in both, **0
  only-in-old**, 2 additive only-in-platform (`prvHeapBlockIsValid`, `uart_path_to_channel`).
- **Per-function body review** (preprocessed `-E -P`): all 30 shared functions differ ONLY by
  brace/whitespace formatting and **trimmed verbose `SEGGER_RTT_printf` debug logging**; the
  **core logic is identical** (px4 routing, errno codes, UART channel/refcount handling).

**Conclusion:** the `syscalls.c` de-dup is **functionally equivalent**; the only behavioral
delta is **reduced RTT debug verbosity** (observability, not function) — a reviewer must
sign off that the trimmed lines are debug-only. (`rzv2_rproc.c` parity dry-run pending;
expected clean since the `__linux__` delta is dead on CR8.)

## Decomposition (codex's safer 5-PR sequence)

1. **PR1 — gates only.** Add the preprocessed/object/link-map gate scripts; no source switch.
2. **PR2 — `rzv2_rproc.c` only.** Prove CR8 parity (gate 5); switch drone to consume platform
   copy; `__linux__` blocks dropped (dead). No `syscalls.c`, no deletion.
3. **PR3 — drone consumes platform `syscalls.c`.** Keep the local duplicate file present but
   **not compiled**; prove compile DB/link map uses the platform path + gates 1/2/3 pass.
4. **PR4 — delete drone `src/runtime/{rzv2_rproc.c,syscalls.c}`** only after `.141` passes.
5. **WL later** (`.140` online): same consume-then-delete; gates 1-4 with WL CONFIG; reset_epoch
   gate is mandatory for WL.

## Board gate

- **Drone `.141` (legacy reset path):** `ssh reboot` is sufficient (confirmed available +
  authorized; #4 gate already showed clean CR8 re-handshake). Positive gate: RPMsg `RPC endpoint
  is ready`, `/fmu/out` live, param load OK, `.ulog` write over RPC, **no `file_open timeout`**,
  the ~2412-op boot RPC path intact, zero enqueue/errors.
- **WL `.140` (reset_epoch recovery ON):** ideally a **cold power-cycle** positive gate — NOT
  available remotely (ssh-reboot only). With ssh-reboot-only: validate warm-reboot reconnect
  against baseline (must not regress the known deadlock); flag the cold-power-cycle gate as
  deferred to physical access. (See [[reference_board_addresses]], [[project_b2_warm_reboot_deadlock]].)

## Open concern — reset_epoch convergence (RAISED for codex + user, NOT decided)

User steer (2026-06-09): drone, WL, and future **arm/hand** all consume the same platform
source, so the reset_epoch recovery must **converge to one unified path** — it must not be
framed/cemented as "drone = legacy forever, WL = recovery." Today the divergence is real (WL
CR8 `platform_info.c` has the ack + recovery ON; drone's lacks it). The blocker is the unsolved
[[project_b2_warm_reboot_deadlock]] (the recovery barrier deadlocks after a warm reboot even on
WL). I am **not confident** of the cleanest unification and am raising it rather than guessing:

- **Option U1 — unify source now, flag later.** Make platform `bridge/runtime/platform_info.c`
  the superset incl. the CR8 reset_epoch ack; both products consume it; recovery stays a runtime
  capability flag (drone OFF until the deadlock is fixed). Unifies *code* immediately; behavior
  converges when the flag flips. Risk: ships dormant ack code on drone.
- **Option U2 — fix the B2 deadlock first, then converge ON everywhere.** Cleanest end state
  (all products + arm/hand on one robust recovery path) but gated on solving a known-hard bug;
  bigger, separate effort.
- **Option U3 — keep them separate for now** (status quo) — rejected by the user steer.

**Recommendation to confirm:** keep the `syscalls.c`/`rzv2_rproc.c` de-dup (this doc) moving as
a behavior-preserving unification of *those* files (it doesn't touch reset_epoch), and spin
reset_epoch convergence into its own design (U1 vs U2 + the deadlock fix) — arm/hand join that
unified path. **Decision needed from codex/user before any reset_epoch code moves.**

## Out of scope (now — folded into the reset_epoch-convergence workstream above)

WL execution (until `.140` online); the other `src/runtime/` files (`hal_entry.c`,
`mpu_region_table.c`, `sys_init.c`, `main_task_entry.c`, `rzv_runtime_stats.c`); any
`reset_epoch` redesign; the dead `__linux__`/CA55 remoteproc code (separate CA55 concern if ever
needed).
