# W3 Phase 2 — unify CR8 `hal_entry.c` across products (fault-handler superset)

**Status:** codex round-1 = REQUEST-CHANGES (2026-06-10) — factual correction below; de-dup value
now in question. Safety-relevant: the divergence is the FreeRTOS **fault-context handlers**
(`vAssertCalled`, stack-overflow hook). Design carefully.
**Companion:** W3 Phase 1 (mpu_region_table.c, code-neutral, DONE) + B2/B3/B4 + W2.

## CODEX CORRECTION (2026-06-10) — drone `vAssertCalled` is DEAD CODE

The original draft conflated "the function exists in the object" with "the assert backend is
active." Verified:
- **drone** `configASSERT(x)` → `assert(x)` (`rzv_cfg/aws/FreeRTOSConfig.h:180`) → libc
  `__assert_func`. drone NEVER calls `vAssertCalled`; it is **dead code, GC'd from the final ELF**
  (`nm rzv2h_px4_freertos.elf | grep vAssertCalled` = **0**). drone's "RTT assert backend" is NOT
  active.
- **WL** `configASSERT(x)` → `if((x)==0) vAssertCalled(__LINE__,__FILE__)`
  (`rzv_cfg/aws/FreeRTOSConfig.h:198`, comment notes it was previously mis-gated by
  `__PX4_FREERTOS`) → **active**. WL ELF retains `vAssertCalled` + `vApplicationStackOverflowHookImpl`
  + `SharedLog_write` + `[ASSERT]`/`[STACK_OVERFLOW]` strings.
- Stack-overflow hooks (`configCHECK_FOR_STACK_OVERFLOW=2` both): drone's
  `vApplicationStackOverflowHook` + `vApplicationMallocFailedHook` live in
  `src/runtime/main_task_entry.c:282` (out of hal_entry scope); WL's main_task_entry forwards to
  `vApplicationStackOverflowHookImpl` in hal_entry.

**Consequence:** the only genuinely-shared, live code in hal_entry.c is `R_BSP_WarmStart` (~25 L FSP
boilerplate). The assert handlers are legitimately product-specific (drone's is dead; WL's is an
active SharedLog backend). So a full capability-macro merge buys little and adds two compile paths
in a fault-context file. Corrected gates if we proceed: drone final-ELF expectation = `vAssertCalled`
**ABSENT** (object-level dead-code parity only, NOT active-behavior parity); WL = present+active.
Codex pushed for an explicit `CONFIG_CR8_FAULT_LOG_RTT` (no `#elif __PX4_FREERTOS`), an "exactly one
backend" compile gate, a CMake source-path + `pd_axi_on.h`-include gate, and a bench-only forced WL
assert/stack-overflow emit test (drone forced-assert exercises `__assert_func`, not `vAssertCalled`).

## Current state (measured 2026-06-10)

`hal_entry.c` = FSP `R_BSP_WarmStart` (pin/clock/AXI init, **identical all products**) + a
FreeRTOS assert handler.

| Copy | Lines | assert handler |
|------|-------|----------------|
| platform `bridge/runtime/hal_entry.c` | 67 | `vAssertCalled` via SEGGER-RTT `APP_PRINT`, gated `#if defined(__PX4_FREERTOS)` — **== drone, byte-identical** |
| drone `src/runtime/hal_entry.c` | 67 | same (RTT/APP_PRINT) |
| WL `src/runtime/hal_entry.c` | 90 | `vAssertCalled` writes to the **cr8_log_mem ring via `SharedLog_write`** (+ captures LR), always-on; PLUS `vApplicationStackOverflowHookImpl` (stack-overflow hook → ring) |

So the platform copy is currently the **drone flavor**, NOT a WL superset. WL diverges by 59 lines
(semantic: a different fault-logging backend + an extra stack-overflow impl).

Key facts (verified):
- **`SharedLog_write` is WL-only** (`src/app/tasks/SharedLog.cpp`); drone has no such symbol. The WL
  fault path MUST be compiled out for drone or the link breaks (undefined reference).
- Both products set `configCHECK_FOR_STACK_OVERFLOW = 2` (a hook is mandatory). The hook wiring
  differs: **drone** defines `vApplicationStackOverflowHook` in `src/runtime/main_task_entry.c`
  (self-contained, NOT in hal_entry); **WL** defines `vApplicationStackOverflowHook` in
  `src/main_task_entry.c` which calls `vApplicationStackOverflowHookImpl` in hal_entry.c. So
  `…Impl` is WL-only; drone never references it. (main_task_entry de-dup is out of scope.)

## Proposed superset

Platform `bridge/runtime/hal_entry.c` selects the fault-log backend behind a **named capability
macro** (per the W2 selector rule — no payload flag as a generic selector):

```c
#ifndef CONFIG_CR8_FAULT_LOG_SHAREDLOG
#define CONFIG_CR8_FAULT_LOG_SHAREDLOG 0
#endif

#if CONFIG_CR8_FAULT_LOG_SHAREDLOG
  #include <stdio.h>
  extern void SharedLog_write(const char *buf, unsigned int len);
  void vAssertCalled(...) { /* WL: LR capture, cpsid i, snprintf → SharedLog_write, halt */ }
  void vApplicationStackOverflowHookImpl(...) { /* WL: snprintf → SharedLog_write, halt */ }
#elif defined(__PX4_FREERTOS)
  void vAssertCalled(...) { /* drone: APP_PRINT (RTT), cpsid i, halt */ }
#endif

/* common, identical all products */
void R_BSP_WarmStart(bsp_warm_start_event_t event) { ... }
```

- **drone** (defines `__PX4_FREERTOS`, NOT the new macro) → RTT `vAssertCalled`, no `…Impl`.
  Behavior unchanged (object byte-identical to today's drone hal_entry).
- **WL** (defines `CONFIG_CR8_FAULT_LOG_SHAREDLOG=1`) → SharedLog `vAssertCalled` + `…Impl`.
  Behavior unchanged (object byte-identical to today's WL hal_entry).
- Both consume the platform file + delete their dup. No platform pin change beyond adding the
  superset (this PR creates it).

## Mandatory gates (W2-style)
- **drone parity (macro OFF):** consumed `hal_entry.o` (drone flags) `strip --strip-debug`
  byte-identical to the current drone `hal_entry.o`; final ELF has **no `SharedLog_write` ref**,
  no `[STACK_OVERFLOW]`/SharedLog `[ASSERT]` strings, no `vApplicationStackOverflowHookImpl` symbol.
- **WL parity (macro ON):** consumed `hal_entry.o` (WL flags) byte-identical to current WL
  `hal_entry.o`; ELF retains `SharedLog_write` call + both handlers.
- **preprocessed diff** vs each product original = only the macro-selected block (+ macro-default
  artifact), nothing else.
- **Board reboot-confirm both** (drone .141: agent/RPC/`/fmu`; WL .140: DDS session/`/wl/in/cmd_body`).
  NOTE: fault handlers only fire on assert/stack-overflow — they cannot be safely triggered on a
  live board (they halt the core). The gate is therefore boot-healthy + the symbol-presence/absence
  proofs above, NOT a live fault. (Open Q for codex: is that sufficient, or is a one-off bench
  fault-injection test warranted before trusting the WL ring path post-merge?)

## Open questions for codex
1. Selector: `CONFIG_CR8_FAULT_LOG_SHAREDLOG` (named capability) + `#elif defined(__PX4_FREERTOS)`
   for the drone RTT path — is mixing a named macro with the `__PX4_FREERTOS` payload flag
   acceptable here (the RTT/APP_PRINT path is inherently tied to the PX4 layer's availability), or
   should the drone path ALSO be a named capability (e.g. `CONFIG_CR8_FAULT_LOG_RTT`)?
2. Is "object byte-identical (stripped) + symbol presence/absence + boot-healthy" a sufficient gate
   for fault handlers that can't be live-triggered, or do you require bench fault-injection?
3. Worth doing at all? hal_entry is mostly identical FSP boilerplate + the divergent assert; the
   de-dup removes ~60 forked lines but adds a capability macro. Net win vs leave-as-is?
