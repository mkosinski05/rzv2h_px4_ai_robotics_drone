# PR-R1 evidence pack — RelWithDebInfo readiness sweep (2026-06-11)

> Per `docs/cr8-relwithdebinfo-migration-plan.md` rev4 (codex APPROVE-FOR-R1). STRICTLY
> evidence-only: the ONLY repo change riding PR-R1 is the `-fcheck-new` addition to the
> RelWithDebInfo CXX row in drone `cross.cmake` (build CONFIG, RelWithDebInfo-only,
> Debug-family-inert — required by plan PR-R1 item 2). No source changes. No deploy:
> the -O2 firmware was built and analyzed on the HOST only; the board never saw it.
> Build: `CMAKE_BUILD_TYPE=RelWithDebInfo RZV_FW_GATE_OVERRIDE=1 RZV_SKIP_CA55_AGENT=ON
> ./compile.sh rebuild` from drone `f8bfc33` + the cross.cmake flag (uncommitted at build
> time, committed as this PR). Toolchain arm-none-eabi-g++ 13.3.1 20240614.

## 0. Headline results

| item | result |
|---|---|
| -O2 build | GREEN, **0 new warnings** (full rebuild log captured, `grep -ci warning` = 0) |
| sdram size | 1,877,028 B vs Debug-family 2,134,092 B (**-257 KB / -12%**) |
| fw-gate behavior | correctly FAIL-CLOSED on the -O2 artifact (size outside Debug band), proceeded only under explicit `RZV_FW_GATE_OVERRIDE=1` — the P0 gate works as designed |
| module set | **IDENTICAL**: 81 `*_main` module entry points, byte-same list in both ELFs |
| `-fcheck-new` | accepted by GCC 13.3 (probe rc=0) and **present in 781/781 C++ TUs** (766 px4 + 15 top-level) of the RelWithDebInfo compile DBs; **0/781 in the Debug DBs** (family untouched) |
| alloc-failure strings | **38/38 retained** at -O2 (none vanished — the rev1-era losses were pre-`-fcheck-new`) |
| high-risk null-checks | **RESTORED in codegen** (objdump proof below) |

## 1. Per-TU effective-flags table (plan item 2)

Last-flag-wins parse of all four compile DBs (px4 DB = `px4/build/rzv/compile_commands.json`,
top-level via `ninja -C Debug -t compdb -x`):

| DB | C++ TUs | eff `-fexceptions` | eff `-fno-exceptions` | `-fcheck-new` | opt level | `-DNDEBUG` |
|---|---|---|---|---|---|---|
| Debug px4 (baseline) | 766 | 766 | 0 | 0 | 651 `-Og` + **115 no-flag (= -O0 default)** | 0 |
| Debug top-level (baseline) | 15 | 15 | 0 | 0 | 15 `-Og` | 0 |
| **RelWithDebInfo px4** | 766 | 766 | 0 | **766** | **766 `-O2`** (0 mixed) | 766 |
| **RelWithDebInfo top-level** | 15 | 15 | 0 | **15** | **15 `-O2`** (0 mixed) | 15 |

- Effective exception mode is UNCHANGED by the migration (all C++ = exceptions ON, both
  families — as established in plan §1).
- NEW baseline fact (corrected per codex evidence-round: these are **115 EXPLICIT final
  `-O0` TUs**, not missing flags — zero no-flag TUs exist): the validated Debug family
  is mixed `-Og`(651)/`-O0`(115) px4-side. The explicit-`-O0` set is flight-critical:
  **ekf2 (43), control_allocator (16), platforms/common (13 — uORB/WQ), logger (7),
  uxrce_dds_client (4), lib/control_allocation (4), lib/parameters (4), sensors (3),
  mc_att_control (2), mixer_module (2)**, plus cdev/drivers/perf/rate_control/systemlib/
  geo/conversion ×1-2. **R3 consequence: for these TUs the migration is a `-O0`→`-O2`
  delta (larger timing/stack shift than `-Og`→`-O2`) — the R3 numeric campaign treats
  them as the highest-risk movers** (they already cover EKF2/control/logger/uxrce, all
  in the R3 metric list).
- Zero mixed-opt TUs in the RelWithDebInfo DBs (the PR-R2 flag-digest gate condition is
  satisfiable as specified).

## 2. operator new / OOM path on the -O2 ELF (plan item 3)

nm on the -O2 ELF: throwing `operator new(unsigned int)` (T, 0x4115705c) + nothrow
variant (T, 0x4115709c) + full exception runtime (`__cxa_throw`, `bad_alloc`,
`_Unwind_RaiseException` — 12 symbols) all linked, exactly as on the Debug ELF.
Failure semantics UNCHANGED by the migration: plain `new` on heap exhaustion → throw
`bad_alloc` → no handler → `std::terminate` → `abort`. The `-fcheck-new` branches are
defense-in-depth (reachable only if a NULL-returning operator new is ever introduced);
per-site RUNTIME reachability resolution remains the PR-R1b/codex-sign-off matter the
plan defines.

## 3. Null-check inventory (plan item 4)

Codegen probe (corrected: side-effecting error branch, the EKF2-selector pattern):
`-O2` deletes the `if (!p) log(...)` branch (0 refs); `-O2 -fcheck-new` KEEPS it
(2 refs) — including with effective `-fexceptions` (the firmware configuration).

High-risk sites verified by objdump on the real -O2 ELF:
- `px4::logger::LogWriter::LogWriter` (log_writer.cpp:48/:56): both `bl _Znwj` are
  followed by `cbz r0, <error-path>`; error paths call `px4_log_modulename`
  ("LogWriterFile/LogWriterMavlink allocation failed"); the constructor call is SKIPPED
  on null (correct -fcheck-new shape).
- `EKF2::task_spawn` (EKF2.cpp:2827 "Failed to create EKF2 selector"): all 3 `bl _Znwj`
  sites followed by `cmp r0, #0` + branch.

Whole-image quantitative sweep — REPRODUCIBLE: `tools/relwithdebinfo/sweep_null_checks.py`
over the full objdump (analyzer for the flags tables:
`tools/relwithdebinfo/analyze_flags.py`, with `--expect-relwithdebinfo` = the PR-R2
digest condition; both committed with this evidence): **364 sites, 317 with a null test
within 5 instructions, 47 without.** Full no-check attribution (complete list, corrected
from the earlier sample-based counts): GyroFFT::init ×24, print_load_buffer ×4,
rzv_init_spi_cdevs ×3, px4_daemon::Pxh::process_line ×2, std::map::operator[] ×2,
vector<xTASK_STATUS>::_M_default_append ×2, RTCMParsing::addByte ×2,
vector<string>::_M_realloc_insert, Mavlink::configure_stream_threadsafe, GPS ctor,
Ringbuffer::allocate, RTCMParsing ctor/reset, the nothrow-new implementation itself,
basic_string::_S_create — i.e. libstdc++/STL internals plus PX4/app sites whose SOURCE
has no null check. **None of these lost a check — they never had one** (upstream
throwing-new style; identical class of behavior in the Debug family).
⇒ **The "deleted null-check" inventory at the final flag set is EMPTY**: every
source-level check survives to -O2 codegen (corroborated by 38/38 alloc-failure strings
retained — an eliminated branch drops its unique literal).

Methodology status per codex: the 5-instruction window + string retention + manual
objdump of the high-risk sites is accepted as R1 TRIAGE, not runtime proof.

**R1b ruling (codex): no mandatory nothrow conversions** for EKF2 selector /
LogWriterFile / LogWriterMavlink before R2. Stated precisely: **this migration
EXPLICITLY ACCEPTS the current upstream-style OOM semantics — heap exhaustion at a
plain-`new` site throws `bad_alloc`, no handler exists, and the firmware terminates
(abort).** The `-fcheck-new`-restored branches are defense-in-depth only; they are NOT
runtime-reachable under the linked throwing `operator new`, and nothing in this pack
claims otherwise.

## 4. nm defined-surface diff (plan item 1)

Debug 16,755 defined syms → -O2 9,659. Only-in-Debug 6,806 (inlined/GC'd locals and
statics — the -Og family keeps far more standalone definitions), only-in-O2 126
(`.constprop`/`.isra`/`.part` optimization clones). Module entry surface (§0) identical;
no module, task entry, or RPC/logger/uxrce API symbol disappears other than by inlining.

## 5. Stack usage, -fstack-usage host half (plan item 5)

898 `.su` files per build compared (max frame per function): 1,666 functions shrink,
2,377 unchanged, 1,211 grow (inlining absorbs callees' frames). Largest growers /
absolute frames to watch in the PR-R3 board campaign (per-task high-water gates):

| function | Debug → -O2 frame (B) |
|---|---|
| do_gyro_calibration | 664 → 1,664 (+1,000) |
| EKF2 imuSample path | 2,496 → 3,072 (+576) |
| (logger) run() | 8,408 → 8,680 (+272) — largest absolute frame |
| _mav_finalize_message_chan_send | 80 → 352 |
| param_save_default_async | 80 → 296 |
| state_listing() | 2,088 → 2,192 |

These are frames, not task high-waters; R3 measures `uxTaskGetStackHighWaterMark`
against the agreed floors (1024 B flight-critical / >30% / 512 B whitelist).

## 6. Restore + reproducibility

After the -O2 evidence build, the default Debug family was rebuilt
(`./compile.sh rebuild`, no overrides): **fw-gate PASS (validated family)**,
sdram = 2,134,836 B, md5 `6d899e3a`. Not byte-identical to the pre-R1 local Debug
build (2,134,092 / `9a2bf090`) — expected: (a) the repo's build-timestamp mechanism
changes the image every rebuild, (b) the merged latch-comment fix shifts line numbers
in remote_storage_rpc.c. The P0 oracle is family-level (size band + canaries + cache
type) BY DESIGN, and it passes. The board (.141) still runs the L2 Debug-family fw
`c2c7fa37` — the -O2 artifact was never deployed.

## 7. Artifacts

`/tmp/r1/` on the build host: `o2_build.log` (full -O2 rebuild log, 0 warnings),
`debug_restore.log`, per-build `compile_commands.json` ×4, ELFs, `su_files.tgz` ×2,
`full_disasm.txt`, nm surfaces, alloc-string lists, analyzer `analyze_flags.py`.
(Transient host evidence; the numbers above are the durable record.)
