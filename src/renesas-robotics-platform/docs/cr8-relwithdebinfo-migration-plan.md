# Drone CR8 flight firmware: validated-Debug(-Og) → RelWithDebInfo(-O2) migration (rev4, 2026-06-11)

> Owner intent: "ưu tiên build với RelWithDebInfo — upstream PX4 cũng dùng RelWithDebInfo,
> tôi muốn giống upstream càng nhiều càng tốt." This doc is the gated migration the P0
> reproducibility fix promised (docs/px4-fw-reproducibility-p0.md §Deliberate follow-up).
> Flight-critical: design → codex → host gates → board campaign → owner flight test.
>
> **rev2** incorporated codex round-1 (all 6 findings verified true) + the GCCRZ finding.
> **rev3** incorporated codex round-2 (all verified true incl. ELF symbol evidence):
> all-C++-effective-`-fexceptions` fact fix, -fcheck-new = RelWithDebInfo only,
> BUILD_TYPE_STAMP moved R4→R2, per-site OOM-reachability proof.
> **rev4** incorporates codex round-3 **APPROVE-FOR-R1** guardrail: PR-R1 is STRICTLY
> evidence-only — NO source change merges under that label; per-site `std::nothrow`
> conversions AND -O2 warning fixes split into **PR-R1b** (separate safety patch with
> explicit Debug-impact evidence, since shared-source changes also re-codegen the
> validated Debug family). Doc nit fixed (§3 R4 wording → PR-R2). Operational gate:
> PR-R1 starts only after logger-B merge + re-pin + CLEAN platform tree.
> **MIGRATION EXECUTED COMPLETE (2026-06-12): R1 (host evidence + -fcheck-new) → R2 (gate table +
> BUILD_TYPE_STAMP + deploy verify) → R3 (board campaign + 9h45 soak, codex R3 CLOSED) →
> R4 (OWNER-CONFIRMED flip, drone `d1b7acc`: compile.sh default = RelWithDebInfo + prepare_board
> want_type default matches; Debug row PERMANENT + rollback = CMAKE_BUILD_TYPE=Debug rebuild).
> REMAINING: OWNER FLIGHT GATE — field flights stay Debug-family until the owner-supervised
> flight test on -O2 passes. Evidence: docs/cr8-relwithdebinfo-r1-evidence.md + r3-evidence.md.**
>
> **rev5 (post-R1-evidence codex round): PR-R1 CLOSED, PR-R2 MAY START.** Corrections
> incorporated: the 115 Debug-baseline TUs are EXPLICIT final `-O0` (not "no-flag") and
> flight-critical (ekf2/control_allocator/platforms-common/logger/uxrce) → named the
> primary R3 risk movers; R2 flag digest now REQUIRES `-fcheck-new` on every C++ TU +
> must read the compile DB (stale-cache hazard: cross.cmake only FORCE-sets
> `_RELWITHDEBINFO` rows when undefined/empty); stale compile.sh "Debug (-O0)" comment
> + wrong help default fixed in the drone repo; R1b ruling = NO mandatory nothrow
> conversions — this migration EXPLICITLY ACCEPTS upstream-style bad_alloc→terminate
> on OOM (restored branches = defense-in-depth only); the R1 analyzers are committed
> reproducibly at `tools/relwithdebinfo/`.

## 1. Current state (verified, corrected)

- The ONLY flight-validated firmware family is **Debug = `-g3 -Og`** — NOT `-O0` (rev1
  wording was wrong; codex round-1 finding #1). Evidence: `cross.cmake:80/:84`
  (`CMAKE_C/CXX_FLAGS_DEBUG "-g3 -Og"` FORCE), top-level `Debug/CMakeCache.txt` and
  `px4/build/rzv/CMakeCache.txt` both `CMAKE_BUILD_TYPE=Debug` with `-g3 -Og` rows,
  `compile.sh:20` default `CMAKE_BUILD_TYPE=Debug`, `compile.sh:11` `BUILD_DIR="Debug"`.
  We refer to it as the **validated Debug family (-Og)** throughout. sdram 2,132,716 B.
- **RelWithDebInfo = `-g3 -O2 -DNDEBUG`** (`cross.cmake:106/:110`). Builds green; sdram
  ≈ 1,871,284 B (-12%). Module set (kconfig) IDENTICAL.
- **Exception semantics (compile-DB last-flag-wins parse + ELF nm, 2026-06-11; corrects
  BOTH rev1 "mixed TUs" and rev2 "top-level genuinely -fno-exceptions" — both were wrong):**
  - **ALL C++ TUs in BOTH trees are effectively `-fexceptions`**: px4 766/766 and
    top-level 15/15. Source: `cross.cmake:76` `CMAKE_CXX_FLAGS_INIT` itself contains
    `-fno-exceptions … -fexceptions` (same string, trailing flag wins), so the override
    reaches every C++ command in both trees.
  - **The REAL R2 hazard (restated):** the entire firmware uses the throwing libstdc++
    `new`/exception runtime on bare-metal FreeRTOS. ELF evidence (nm on the validated
    Debug ELF): throwing `operator new(unsigned int)` (T), `operator new(…, nothrow_t)`
    also present, `__cxa_throw`, `__cxa_allocate_exception`, `std::bad_alloc`,
    `_Unwind_RaiseException`, `__gxx_personality_v0`, `__verbose_terminate_handler`,
    `std::terminate`, `abort` — all linked. On heap exhaustion plain `new` THROWS
    `bad_alloc`; with no handler the path is terminate → abort. -O2 deletes the old
    `if (!ptr)` checks legitimately per throwing-new semantics — and those branches are
    **unreachable at runtime even if codegen restores them**, unless the site is
    converted to `std::nothrow`.
  - `-fcheck-new`: **0 TUs in either tree.**
- **NEW ROOT-CAUSE FINDING (GCCRZ):** drone `cross.cmake:44/:49` force
  `CMAKE_C/CXX_COMPILER_ID GCCRZ` (e²studio-era heritage, skips compiler probing). PX4's
  `px4_add_common_flags()` IS called (`px4/CMakeLists.txt:385`) and its common block
  applies (`-freciprocal-math` etc. present in the DB), but the
  `elseif(... STREQUAL "GNU")` branch is **silently skipped** → the entire upstream
  GNU flag set is missing from our build: `-fcheck-new`, `-fno-builtin-printf`,
  `-fno-strength-reduce`, `-Wformat=1`, `-Wunused-but-set-variable` (all verified 0/765).
  Consequence: **adding `-fcheck-new` is RESTORING upstream behavior, not diverging**
  (upstream precedent: `px4/cmake/px4_add_common_flags.cmake:133-136`, NuttX also pairs
  `-fcheck-new` with `-fno-exceptions`).
- px4_external inherits the top-level `CMAKE_BUILD_TYPE` (CMakeLists.txt:95) — one
  switch covers both trees; the P0 enforcement already hard-checks both caches.

## 2. Why migrate (owner's instinct is right)

- CPU headroom: -Og keeps debuggability constraints; EKF2/mc_*_control/uxrce
  serialization at -O2 run significantly faster → more margin on the 800 MHz CR8.
- Smaller firmware (-261 KB), shorter boot copy, less ITCM/SDRAM pressure.
- Upstream-parity: timing behavior and codegen closer to what upstream PX4 validates.

## 3. Risks (what the campaign must retire)

- **R1 — global timing shift.** Every task/ISR gets faster: interleavings change.
  Watchpoints: OpenAMP poll/handshake (W2 reset_epoch barrier, DRIVER_OK timing),
  logger-B stream pacing (20 ms ring poll, 500 ms ack waits — wall-clock, should be
  insensitive, but producers speed up), uxrce client timing, sensor I2C/SPI paths.
- **R2 — `new` null-check / OOM semantics. DECIDED (codex rounds 1+2):**
  - `-fcheck-new` is added **for the RelWithDebInfo configuration ONLY** (codex round-2
    blocker 2, option 1): it is a safety knob of the -O2 migration, and touching the
    Debug rows would silently re-codegen the validated Debug family and destroy its
    rollback/source-rebuild parity. The Debug family stays byte/behavior-baseline
    UNTOUCHED. (If anyone later wants Debug+fcheck-new, that is its own re-baseline +
    board gate.)
  - `-fcheck-new` codegen restoration is **NOT sufficient proof** for any deleted-check
    site (the linked `operator new` THROWS — §1 — so a restored `if (!ptr)` branch is
    still unreachable at runtime). Per-site resolution requirements are in PR-R1 item 4.
  - High-risk known sites: EKF2 selector ("Failed to create EKF2 selector"),
    LogWriterMavlink ("allocation failed").
- **R3 — stack usage changes** (usually shrinks at -O2, inlining can grow frames):
  numeric floors in PR-R3.
- **R4 — gate re-baseline + build-dir naming.** The P0 artifact gate's reference is
  -Og-specific BY DESIGN; must flip atomically. AND: `compile.sh:11` hard-codes
  `BUILD_DIR="Debug"`, `prepare_board.sh:59-60` hard-codes `Debug/rzv2h_px4_freertos_*.bin`
  — flipping the default while artifacts live under `Debug/` recreates the P0 confusion
  class. Addressed in **PR-R2 item 6** (stamp + deploy verification, active before the
  R3 board campaign); PR-R4 only flips the default.
- **R5 — debuggability.** RelWithDebInfo keeps -g3 but stepping is optimized;
  acceptable (upstream norm), J-Link/RTT unaffected.
- **(recorded, out of scope here) GCCRZ flag-set gap.** Codex round-2 concurs: do NOT
  fix `CMAKE_CXX_COMPILER_ID`/GCCRZ or restore the full GNU branch before the -O2 flip
  (it adds warnings AND codegen flags — `-fno-builtin-printf`/`-fno-strength-reduce` —
  another independent firmware variable). **This migration restores exactly ONE safety
  flag: `-fcheck-new` (RelWithDebInfo only). The upstream-parity claim therefore remains
  PARTIAL until the GCCRZ cleanup lands as its own gated workstream.**

## 4. Plan (each step gated)

- **PR-R1 (host, no flip, STRICTLY EVIDENCE-ONLY — codex round-3 guardrail): -O2
  readiness sweep + evidence pack.** Build RelWithDebInfo with
  `RZV_FW_GATE_OVERRIDE=1`. **No source change merges under this label** — new -O2
  warnings are INVENTORIED (file:line + class), per-site fixes may be PROTOTYPED on a
  branch for the evidence, but every source change lands in PR-R1b. Evidence pack:
  1. Module-set parity (apps/strings) + nm defined-surface diff (expect dead-branch
     removals only).
  2. **Per-TU effective-flags table from the RelWithDebInfo `compile_commands.json`:**
     every C++ TU listed with final effective exception mode (last-flag-wins parse) and
     `-fcheck-new` presence (must be all 766+15 C++ TUs **in the RelWithDebInfo DB**;
     the Debug DB must show ZERO `-fcheck-new` — Debug family untouched, codex round-2).
  3. **`operator new`/OOM-path identification (pre-answered on the Debug ELF, §1 —
     re-verify on the -O2 ELF):** nm + linker map confirming which operator new is
     linked and the failure path (throw bad_alloc → terminate → abort, or any custom
     handler); one paragraph stating the failure semantics.
  4. **Deleted-null-check inventory with RUNTIME-REACHABILITY resolution (codex
     round-2 blocker 5):** objdump/source list of EVERY plain-`new` site whose
     null-check the -O2 build removed (known members: EKF2 selector
     "Failed to create EKF2 selector", LogWriterMavlink "allocation failed"). Branch
     restoration via `-fcheck-new` alone is NOT acceptable proof (unreachable under
     throwing new). For EACH site the pack records the CHOSEN resolution, one of:
     (a) convert to `std::nothrow` + explicit check (preferred for the high-risk
         sites) — **the conversion itself lands in PR-R1b, not here**;
     (b) fault-injection proof that allocation failure actually reaches the branch;
     (c) explicit owner/codex sign-off that bad_alloc→terminate on OOM is accepted
         for that site.
- **PR-R1b (source changes split out — codex round-3): per-site safety conversions +
  -O2 warning fixes.** Everything PR-R1 inventoried that needs a source edit lands
  here, with **explicit Debug-impact evidence**: these are shared-PX4/source changes
  that also re-codegen the validated Debug family, so the PR must show, per change,
  either (i) Debug object/behavior parity (stripped-object compare under exact Debug
  flags — the W-phase parity pattern) or (ii) an explicit Debug re-baseline + board
  gate before the change is treated as rollback-safe. Until PR-R1b merges, "Debug
  rollback parity" claims refer to the pre-R1b source state. px4-fork changes land on
  `feature/ros2-follow` with the usual lockstep re-pin.
  5. `-fstack-usage` per-task frame report vs -Og.
  6. `-fcheck-new` acceptance probe on arm-none-eabi-gcc 13.3 (expect accept; GCC
     documents it; it is a no-op only where `new` cannot return NULL).
  Codex reviews the pack before R2.
- **PR-R2 (gate re-baseline, still no flip): structural, not just canaries.**
  Rework `check_fw_artifact` to a per-build-type reference table where each row has:
  1. size band (±5%);
  2. canary strings — RelWithDebInfo row: `rpmsg-logger-1` (NS name), an
     `EKF2_DELAY_MAX`-class param string, a logger session marker (e.g. slow-fsync /
     `logger_sd_write` string) — all verified present at -O2;
  3. **structural checks:** (a) BOTH CMakeCache files (top-level + px4_external) report
     `CMAKE_BUILD_TYPE` == the requested type; (b) **effective flag digest** from the
     compile DB: the RelWithDebInfo row requires `-O2 -g3 -DNDEBUG` effective **AND
     `-fcheck-new` on EVERY C++ TU** (post-R1 it is a required semantic flag of the
     family, not an accessory) and FAILS if any TU's final opt level is `-Og`/`-O0`.
     The digest MUST come from the compile DB, never from cmake source: `cross.cmake`
     only FORCE-sets the `_RELWITHDEBINFO` rows when the cache value is
     undefined/empty, so a STALE RelWithDebInfo cache silently retains old flags —
     exactly what the DB digest/stamp catches (codex evidence-round finding).
     Reference checker: `tools/relwithdebinfo/analyze_flags.py --expect-relwithdebinfo`;
     (c) **module manifest:** hash of the sorted `libpx4.a` member list (or the
     compile-DB source-file manifest) pinned per row — catches silent kconfig/module
     drift that size+canaries can miss;
  4. fail-closed: any build type NOT in the table is rejected (`RZV_FW_GATE_OVERRIDE=1`
     remains the only bypass);
  5. **the Debug(-Og) row stays in the table PERMANENTLY** (rev1's "remove Debug
     reference" contradicted its own rollback section — resolved per codex: keep);
  6. **BUILD_TYPE_STAMP + deploy verification (moved here from PR-R4 — codex round-2
     blocker 3: PR-R3 deploys -O2 to the board, so the deploy path must stop trusting
     `Debug/*.bin` BEFORE that campaign):**
     (a) `compile.sh` writes a `BUILD_TYPE_STAMP` file next to the artifacts
         ({build type, effective flags digest, both CMakeCache checksums});
     (b) `compile.sh deploy-cr8` verifies the stamp + both CMakeCache rows against the
         requested/known type before copying any `.bin`;
     (c) `prepare_board.sh` verifies the stamp before copying bins;
     (d) missing/unknown/mismatched stamp → fail closed. Path alone is never trusted.
     The `Debug/` directory NAME is kept (e²studio configuration.xml/memory_regions.ld
     coupling + parity-tooling churn); the stamp+gates carry the semantics.
- **PR-R3 (board campaign on .141, bench, props off): quantitative.** Deploy -O2 fw
  (backups kept). Functional: boot RPC ops == baseline count, /fmu=51, logger-B STREAM
  session (pyulog clean, 0 dropouts, acked close), agent restart-mid-log, 3× restart +
  reboot soak, multi-hour bench soak with telemetry build (CONFIG_RZV_MEM_TELEMETRY=ON).
  **Highest-risk movers (R1 finding): the 115 px4 C++ TUs that are EXPLICIT `-O0` in
  the validated Debug family — ekf2 (43), control_allocator (16), platforms/common (13),
  logger (7), uxrce_dds_client (4), mc_att_control (2) … — experience a `-O0`→`-O2`
  delta, larger than the `-Og`→`-O2` of the rest. The numeric table below already
  covers exactly these subsystems; treat their rate/latency/stack rows as the primary
  pass/fail signals.**
  **Numeric pre/post table (Debug-family baseline vs -O2), minimum set:**
  1. uORB/PX4 rates: `vehicle_imu`, `sensor_combined`, `vehicle_attitude`,
     `actuator_controls`/`actuator_outputs`, `vehicle_status`;
  2. EKF2/control `perf counter` output where available;
  3. OpenAMP: DRIVER_OK latency, endpoint-ready latency, reset_epoch handshake latency,
     rpmsg no_buf/retry counts;
  4. logger-B: stream ack-timeout count, p99/max ack latency, ring occupancy high-water,
     dropped chunks, pyulog clean;
  5. heap min-free + allocation-failure count;
  6. per-task stack high-water in BYTES.
  **Stack floors (block the flip if violated):** any flight-critical task <1024 B free,
  OR any flight-critical task losing >30% headroom vs the Debug baseline; non-critical
  tasks <512 B free require an explicit whitelist entry with rationale.
- **PR-R4 (final flip only — codex round-2: approve only as final default flip after
  R3 evidence + owner confirmation).**
  1. `compile.sh` default → RelWithDebInfo (both trees flip TOGETHER via the one
     inherited `CMAKE_BUILD_TYPE` — single variable; P0 proved split-cache build types
     are a real hazard; no px4-first two-step). The stamp/deploy gates are ALREADY
     active from PR-R2.
  2. P0 doc + this doc updated; Debug row retained (see PR-R2.5).
  3. Owner confirmation window before merge.
- **OWNER GATE (before field flight):** a supervised flight test by the owner on the
  -O2 firmware. Until then the board may run -O2 on the bench but field flights stay
  on the validated Debug-family artifact.
- **No -O1 phase.** Codex concurs: it adds an unvalidated third family and noise. If
  PR-R3 fails, -O1 may be used as a DIAGNOSTIC bisect tool only, never a deliverable.
- Rollback at every step: SD keeps the Debug-family bins (`*.preR3` naming),
  `CMAKE_BUILD_TYPE=Debug` env rebuilds the validated family (P0 enforcement
  auto-reconfigures both trees), gate table keeps the Debug row permanently.

## 5. Sequencing vs in-flight work (codex round-1, practical note)

**This migration starts only AFTER logger-B option B is merged and the platform tree is
clean** (the enable preset is currently uncommitted in the platform working tree; the
logger-B campaign baselines were measured on the Debug family). Running both at once
would mix two variables in every evidence pack. Order: logger-B residual-confirm →
commit enable + re-pin → THEN PR-R1.

## 6. Resolved questions (rounds 1+2)

1. R2 policy: **`-fcheck-new` required, RelWithDebInfo ONLY** (Debug family untouched —
   rollback parity). Per-site OOM-reachability resolution required in PR-R1 item 4
   (nothrow-convert / fault-inject / sign-off; codegen restoration alone insufficient).
2. Canaries: 3 strings as listed PLUS structural checks (cache type ×2, flag digest,
   member manifest, fail-closed unknown types) PLUS stamp/deploy gates (R2 item 6).
3. Stack floor: 1024 B flight-critical / >30% regression / 512 B non-critical
   (whitelist).
4. No -O1 intermediate; bench soak (hours) + numeric table + owner flight test.
5. Both trees flip TOGETHER (single variable).
6. GCCRZ (round-2): no COMPILER_ID fix / no full GNU-branch restoration inside this
   migration; tracked as a separate workstream; upstream-parity claim stays PARTIAL
   until then.
7. Exception normalization (round-2): NOT in this migration — truly disabling
   exceptions would change the validated Debug family and likely PX4 behavior. This
   doc now documents the current effective mode correctly (all C++ = -fexceptions);
   any normalization is its own future gated workstream.
8. PR-R1 evidence-only guardrail (round-3 APPROVE-FOR-R1): no source-change merges
   under PR-R1; `std::nothrow` conversions and -O2 warning fixes ride PR-R1b with
   per-change Debug-impact evidence (parity proof or explicit Debug re-baseline).
   Operational: PR-R1 starts only after logger-B merge + re-pin + clean platform tree.
