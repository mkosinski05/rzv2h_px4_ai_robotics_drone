# P0: drone CR8 firmware reproducibility — root cause + fix (2026-06-10)

## Symptom
`compile.sh rebuild` (run by the user, ~16:53) wiped `Debug/` + `px4/build/` and the
fresh build produced firmware **261 KB smaller** than the board-validated artifact
(1,871,284 vs 2,132,716 bytes), with flight-relevant content missing (strings-diff:
EKF2-selector branch, mavlink-instances paths, LogWriterMavlink, matrix/const debug
strings). The validated firmware appeared unreproducible.

## Root cause (proven, NOT kconfig drift)
**`CMAKE_BUILD_TYPE` drift between the long-lived build trees and compile.sh's
default.** The historical `Debug/` + `px4/build/rzv` trees (originally created by the
e²studio flow — the directory is literally named `Debug/`) carried
`CMAKE_BUILD_TYPE=Debug` (-O0) in their CMake caches. `compile.sh` line 16 defaults to
**RelWithDebInfo** (-O2) — a value that NEVER matched the validated artifact; it only
bites when the caches are recreated (`rebuild`). At -O2 the compiler eliminates
provably-dead branches — e.g. it may treat plain `new` as non-null/throwing and remove
the `if (!ptr)` null-check branch, so the "Failed to create EKF2 selector" /
"LogWriterMavlink allocation failed" strings vanish (codex wording note: the px4 TUs
build with mixed -fno-exceptions/-fexceptions flags, so the per-TU mechanism is not
pinned; the canary evidence is EMPIRICAL — strings present at -O0, absent at -O2) —
and shrinks the code 261 KB, hence the misleading "missing modules" look.
Module set (kconfig) is IDENTICAL: `default.px4board` unchanged since board bringup;
canary check on a Debug-built px4 lib restored every missing string.

This also resolves the **W1 size-audit mystery** (board-stale 1,869,068 vs new
2,130,196): the same bimodal build-type effect, observed in the other direction.

## Recovery evidence (host + board, 2026-06-10 evening)
1. px4 lib rebuilt `-DCMAKE_BUILD_TYPE=Debug` → both canary strings PRESENT.
2. Top-level reconfigured `Debug` + relink → sdram **EXACT size match 2,132,716**;
   **itcm BYTE-IDENTICAL** (md5 58fd0bc0 == board); sdram delta vs board = **31
   bytes** = the embedded `__DATE__/__TIME__` run (offsets 1685905-33) + a handful of
   branch-immediates from the L1 stub-pool permutation (analyzed + proven cosmetic in
   the L1 commits). ZERO semantic string differences.
3. **.141 board gate PASS** with the recovered build (md5 be2a266e, includes the
   inert F2+L1 tree deltas): boot RPC ops **2412 == baseline exactly**, /fmu=51,
   vehicle_status 1.757 Hz, 0 errors, agent restart-confirm OK. Backup of the prior
   artifact kept at `/boot/cr8_data/*.preP0fix` (eb5e10ac).

## Fix (codex round 2026-06-10: APPROVE root-cause/recovery, REQUEST-CHANGES on the
## 1-line-only shape — hardening below was REQUIRED and is implemented)
Implemented in drone compile.sh (all codex-required, tested with a full
RelWithDebInfo↔Debug round-trip):
1. Default `CMAKE_BUILD_TYPE=Debug` (the only flight-validated type).
2. HARD cache-vs-request enforcement for BOTH caches: top-level `Debug/CMakeCache.txt`
   mismatch → forced reconfigure (configure_super); px4 `px4/build/rzv/CMakeCache.txt`
   mismatch → cache + configure/build stamps purged and the px4 build forced
   (the ExternalProject keeps its own cache and the top-level reconfigure never
   refreshes it — codex P1).
3. FAIL-CLOSED artifact gate `check_fw_artifact` on every build AND deploy-cr8:
   prints effective build type + sdram size/md5; fails (exit 1) if size leaves the
   validated band (2,132,716 ±5%) or either -O0 canary string is missing
   ("Failed to create EKF2 selector", "LogWriterMavlink allocation failed"), unless
   `RZV_FW_GATE_OVERRIDE=1` is set explicitly.
Test evidence: Debug build → gate PASS (2,132,716); `CMAKE_BUILD_TYPE=RelWithDebInfo`
→ both mismatch guards fire, -O2 fw built, gate FAILS rc=1 (size + both canaries);
plain rebuild → auto-recovers to Debug, gate PASS, itcm byte-identical 58fd0bc0.

## Deliberate follow-up (recorded, NOT now)
Migrating flight firmware to -O2 (RelWithDebInfo) is plausibly DESIRABLE (smaller,
faster control loops) but is a REAL behavior change (timing, dead-branch elimination)
that needs its own design + codex + full board campaign. Until then, Debug (-O0) is
the validated configuration and the default must say so.
