# Layout Phase E — soc_platform unification (rev3, 2026-06-10)

> rev2: codex round-1 REQUEST-CHANGES (6 findings) incorporated — structural+MPU invariant
> gate (was literals-only), unambiguous reinit contract (file-scope guard), compile-DB gate
> asserts defines/include-dirs/transitive-include proof, WL pin bump isolated + agent-gated
> (PR-E2a), rg stale-reference gate for the deletions. Agent logger stays out of scope.
> rev3: codex round-2 REQUEST-CHANGES incorporated — MPU gate made CORE-AWARE (core0/core1
> tables differ: core1 r6=0x41800000/r7=0x42800000/r10=0x42000000; r8/r9 shared — rev2's
> single expected map would have failed on the real file), `-M` runner fully specified
> (command rewrite rules, response files, force-include preserved), compile-and-inspect
> oracle added beside the textual resources_init parse (GCC branch), E2a include-order claim
> restated per-TU.

Phase E of `docs/cr8-platform-source-layout-plan.md`: make the platform the single source for
the per-product `src/soc_platform/` trees (drone 7 files / WL 6 files). Flight-critical:
these files pin the CR8<->CA55 OpenAMP memory map and the resource-table lifecycle.

Discipline: design -> codex (adversarial) -> incorporate -> execute -> host parity gates ->
board gates (.141 + .140) BEFORE merge. Add-only (bridge/* canonical, no renames).

## 1. Inventory + 3-way diff evidence (measured 2026-06-10, all repos clean)

Tree state: platform `e61b677`, drone `13d029a` (pins e61b677), WL `b5b7840` (pins 67b782e).

| File | platform canonical | vs drone | vs WL | risk class |
|---|---|---|---|---|
| `rsc_table.c` | `bridge/openamp/` (== WL byte-identical) | drone LACKS idempotent guard; RELIES on re-init at agent disconnect | identical | **E1 — semantic conflict (see §2.1)** |
| `rsc_table.h` | `bridge/openamp/` | comments + `#ifndef __linux__` prototype block only | comments only | E1 — ABI identical (check-rsctbl-abi.py enforces, 4 copies) |
| `OpenAMP_RPMsg_cfg.h` | `bridge/openamp/` (capability-gated superset) | drone = superset with `CONFIG_RPMSG_LOGGER` unconditionally on | WL = superset with it off | **E1 — needs `-DCONFIG_RPMSG_LOGGER=1` on drone CR8 (see §2.2)** |
| `rzv_sdram_layout.h` | none — drone-only today | n/a | n/a (WL has no copy) | E1 — pure relocation + shared-address ABI (see §2.4) |
| `platform_info.h` | `bridge/runtime/` (== WL byte-identical) | dead `__linux__` blocks + missing `platform_get_virtio_status` prototype | identical | E2 — near-inert (see §2.3) |
| `pd_axi_on.c` | `bridge/openamp/` (== drone == WL, 3-way byte-identical) | identical | identical | E2 — trivial |
| `pd_axi_on.h` | none (platform missing the header) | n/a (drone == WL byte-identical) | n/a | E2 — trivial add |

Vring/SHM/rsctbl address literals agree across all copies today (drone-vs-WL cfg diff is ONLY
the logger lines; rsc_table.h diff is ONLY comments/prototypes). The Linux DTB is the third
hard-coded site (outside these repos) — covered by the new gate as a pinned contract (§4.1).

## 2. Semantic deltas — the real risk list

### 2.1 `rsc_table.c`: idempotent guard vs drone re-init-on-disconnect (FLIGHT-CRITICAL)

- platform/WL `init_resource_table()` has a `static bool s_initialized` guard: "skip if already
  initialized so we don't clobber the DRIVER_OK status that the MASTER (CA55) may have already
  set". WL calls it ONCE (`src/runtime/sys_init.c:162`); the guard is belt-and-braces there.
- drone calls it TWICE in the OpenAMP watchdog task (`src/runtime/main_task_entry.c`):
  - `:643` at task start (boot init), then waits for DRIVER_OK;
  - `:686` after DRIVER_OK drops (agent exited) — **deliberate re-init** so the next agent
    instance parses a clean table, before `cleanup_openamp_transport()`.
  Validated behavior: W2 PR3 .141 gate included "agent restart/reconnect 2/2".
- Naive switch to the guarded canonical would silently turn `:686` into a no-op → stale
  vring/status state for the reconnecting agent. **This is the one place Phase E can break
  flight firmware.**

**Design (rev2 — explicit contract, codex finding 4):** the current guard is a
function-local static inside `init_resource_table()`; it moves to file scope so both entry
points share one state. Canonical `bridge/openamp/rsc_table.c`:

```c
static bool s_rsctbl_initialized = false;

static void rsctbl_copy_init_image(void)
{
    memcpy(resources, resources_init, sizeof(resources_init));
    s_rsctbl_initialized = true;
}

/* Idempotent boot init: copies the init image at most once so a later call
 * cannot clobber DRIVER_OK already set by the CA55 master. */
void init_resource_table(void)
{
    if (s_rsctbl_initialized)
        return;
    rsctbl_copy_init_image();
}

/* Unconditional re-arm: ALWAYS copies the init image (drone watchdog
 * agent-disconnect path). Leaves the guard TRUE. */
void reinit_resource_table(void)
{
    rsctbl_copy_init_image();
}
```

**Contract (no path ever sets the guard back to false):**

| sequence | effect |
|---|---|
| `init` (first) | copy, guard -> true |
| `init` after `init` | no-op |
| `reinit` (any time) | copy, guard stays true |
| `init` after `reinit` | no-op |

CR8 cold/warm restart note: the guard has static storage duration, so its reset is tied to
C-runtime .data/.bss re-initialization. Every CR8 restart path in use (U-Boot reload of
`*_sdram.bin` to 0x41008000 + core reset; agent-triggered soft reset -> remoteproc reload)
re-runs the startup .data copy, so the guard restarts `false` exactly when `resources` is
also re-initialized — there is no path that preserves `s_rsctbl_initialized` across a
firmware restart while losing table content. (The .141 board gate's reboot + restart cycles
exercise both paths.)

Both prototypes go in the canonical `rsc_table.h` `#ifndef __linux__` block (superset of the
drone block). Drone `main_task_entry.c:686` switches to `reinit_resource_table()`; `:643`
stays `init_resource_table()` (first call -> guard passes -> memcpy, identical to today).
Net drone semantics: bit-for-bit identical sequence of memcpys; WL: unchanged (+1 dead
function, expected GC'd).

**Call-site proof (PR-E1 gate):** `objdump -d` the drone .elf: the watchdog TU's relocations/
disassembly must show exactly one call to `init_resource_table` (boot) and one to
`reinit_resource_table` (reconnect path); zero other callers of either across the firmware
(`nm`/map cross-check). WL .elf: `init_resource_table` called from sys_init only;
`reinit_resource_table` unreferenced (GC'd, or present-but-uncalled — both acceptable, gate
records which).

### 2.2 `OpenAMP_RPMsg_cfg.h`: logger channel gating

- Platform canonical already gates `CFG_RPMSG_SVC_NAME2 "rpmsg-logger-0"` behind
  `CONFIG_RPMSG_LOGGER` (and includes `rzv2h_platform_config.h`).
- **Nobody defines `CONFIG_RPMSG_LOGGER` anywhere today** (verified across all 3 repos).
  Today's resolution: include-order. Both products put `src/soc_platform` BEFORE the platform
  bridge dirs on `-I`, so every CR8 TU (including consumed platform TUs such as
  `bridge/runtime/platform_info.c`, whose own-dir quote-include only finds `platform_info.h`)
  picks the PRODUCT cfg header: drone -> logger unconditional, WL -> no logger.
- CR8 consumer: drone `src/runtime/main_task_entry.c:420,:429` creates the logger endpoint.
- **Production finding (behavior-neutral for this phase, recorded):** the CA55 agent built from
  the platform tree (the production agent on .141 since #4) compiles against the platform cfg
  with `CONFIG_RPMSG_LOGGER` undefined -> `CUSTOM_AGENT_HAS_RPMSG_LOGGER=0` -> the agent-side
  logger fast-path (and its `rzv_sdram_layout.h` include) is compiled OUT, while CR8 still
  announces `rpmsg-logger-0`. The channel is currently unbound on drone. Phase E preserves
  this exact state (CR8 keeps the endpoint; agent stays logger-OFF). Re-enabling the agent
  logger is a separate, explicitly-gated decision — NOT this phase.

**Design:** drone adds `CONFIG_RPMSG_LOGGER=1` to the `px4_rzv` INTERFACE compile definitions
(CMakeLists ~:270 — reaches the .elf and, via `target_link_libraries(... px4_rzv)`, the
syscalls OBJECT target). WL adds nothing. Then both products' CR8 builds compile the platform
cfg with identical preprocessed output to their current product cfg (gate §4.2).

### 2.3 `platform_info.h` (drone delta)

Drone copy serves the dead legacy in-repo agent heritage: `#ifdef __linux__` MBX/IRQ/printf/
`ipi_info` variants — all dead on CR8 (`__linux__` undefined; proven in B2/W2 preproc work).
Remaining real delta: canonical declares `platform_get_virtio_status()` (drone's lacks it) —
prototype-only; the function is already compiled into drone (consumed platform
`platform_info.c`) and proven `--gc-sections`-discarded in the W2 PR3 .141-gated firmware.
Switch = delete drone copy; `-I` falls through to `bridge/runtime/`.

### 2.4 `rzv_sdram_layout.h` relocation

Drone-only file: CR8<->CA55 shared-SDRAM scratch map (cmds/params/config/extras windows
@0x41700000-0x41740000 + logger SHM 0x41740000 +0x80000), self-guarded by
`static_assert`/`_Static_assert` overlap checks. Consumers:
- CA55 agent `bridge/agent/core/custom_agent.cpp:65` — only under `CFG_RPMSG_SVC_NAME2`
  (currently compiled out; the agent CMakeLists comment documents the product `-I` contract);
- drone `px4/boards/renesas/rzv/src/shim/px4/px4_startup_shim.cpp`;
- drone `src/rpc/remote_storage_rpc.c` (D4-deferred file, stays drone-local).

**Design:** add canonical at `bridge/openamp/rzv_sdram_layout.h` (next to the cfg header; the
agent already has `../openamp` on `-I`, so a future logger-ON agent build resolves it with no
product `-I` injection — removes the documented product-include hack). Drone consumers resolve
via the bridge/openamp `-I` already present on the .elf/syscalls targets; px4 shim TUs get it
via the `px4_rzv` INTERFACE include dirs (swap `src/soc_platform` -> platform bridge dirs
there). Single-source after the move -> no duplicate-drift gate needed; address literals are
pinned by the new memmap gate (§4.1). WL untouched (no consumer).

## 3. Decomposition — 4 gated steps (rev2: WL pin bump isolated)

Same proven shape as A/B/W2/W3: platform canonical first, then one switch PR per product,
each board-gated before merge. rev2 adds PR-E2a: the WL pin jump 67b782e -> E0 crosses
Phase C (vendor submodule) and D1/D2 (`bridge/agent/core/rpc/openamp_rpc.h` became a shim —
**consumed by the WL agent core build**), so the bump lands alone with agent parity evidence
before any WL source switch (codex finding 5).

### PR-E0 (platform only, no product/board change)
1. `bridge/openamp/pd_axi_on.h` — byte-identical add.
2. `bridge/openamp/rzv_sdram_layout.h` — byte-identical add (content == drone copy).
3. `bridge/openamp/rsc_table.c` — file-scope guard + `reinit_resource_table()` (§2.1 contract).
4. `bridge/openamp/rsc_table.h` — superset prototype block:
   `#ifndef __linux__ { get_resource_table; init_resource_table; reinit_resource_table }`.
   No ABI-relevant bytes change (check-rsctbl-abi.py must still PASS on all 4 copies).
5. `tools/check-openamp-memmap.py` — new invariant gate: literals + structural wiring +
   MPU/cacheability + containment (§4.1, codex findings 1+2).
Host gates: check-rsctbl-abi.py PASS; new memmap gate PASS on platform + both product copies;
`cmp` pd_axi_on.h / rzv_sdram_layout.h vs drone originals; WL-flags compile of the new
rsc_table.c: defined-surface ⊇ old, additive-only {reinit_resource_table,
rsctbl_copy_init_image}, `init_resource_table` codegen reviewed (guard relocation only).

### PR-E1 (drone switch, .141-gated)
1. CMakeLists: sources `src/soc_platform/{pd_axi_on,rsc_table}.c` -> platform bridge/openamp
   paths (:300, :308); add `CONFIG_RPMSG_LOGGER=1` to `px4_rzv` INTERFACE defs (~:270);
   replace the three `-I src/soc_platform` entries (:253 px4_rzv INTERFACE, syscalls target,
   .elf target) — px4_rzv INTERFACE needs bridge/runtime + bridge/openamp added (px4 shim TUs).
2. `src/runtime/main_task_entry.c:686` -> `reinit_resource_table()`.
3. Delete all 7 `src/soc_platform/*` files + the dir.
4. Re-pin submodule (STAGE the gitlink before compile.sh — known gotcha).
Gates: §4.2 host set (incl. hardened compile-DB gate + rg stale-reference gate) + call-site
proof (§2.1) + .141 board gate (§4.3).

### PR-E2a (WL pin bump ONLY, no source change — codex finding 5)
1. Re-pin WL submodule 67b782e -> E0 SHA. Nothing else.
   Environment note: the bump crosses Phase C, which added the NESTED submodule
   `third_party/Micro-XRCE-DDS-Client` to the platform repo — WL's `compile.sh`
   (`git submodule update --init --recursive`) will clone it on first build (network fetch;
   drone already exercises this path at pin e61b677). Include-order basis for the parity
   expectation, stated PER TU (rev3): the TUs that can see E0's `rsc_table.h` prototype edit
   are exactly those compiled with `src/soc_platform` on `-I` AND including `rsc_table.h` —
   on the WL `.elf` target (`src/soc_platform` precedes the bridge dirs) these resolve the
   PRODUCT copy, so the edit does not enter them; the `asxxx_syscalls` OBJECT target has no
   `src/soc_platform` on `-I` and its TU (`syscalls.c`) includes neither `rsc_table.h` nor
   the cfg, so it is unaffected either way. The per-TU `-M` dep-list run at E2a (same runner
   as §4.2) VERIFIES this resolution claim instead of assuming it; only then is the
   stripped-object parity oracle meaningful.
2. Gates — prove the crossed commits (C vendor submodule, D1/D2 RPC header shim, E0 adds) are
   no-ops for everything WL builds:
   - CR8 firmware: rebuild (DDS+HIL config) at BOTH pins (67b782e checkout, then E0) and
     compare per-TU `strip --strip-debug` objects — expected byte-identical for every TU
     (WL still compiles its own src/soc_platform at this step; E0 files not yet consumed;
     consumed platform TUs bridge/runtime/* untouched by C/D1/D2/E0 except rsc_table.h,
     which WL TUs resolve to src/soc_platform via -I order). NOTE: final `.bin` md5 is NOT
     the oracle — the firmware embeds `__DATE__`/`__TIME__` (established gotcha); any TU
     using those is excluded from byte-compare and listed. Any non-timestamp object delta =
     STOP and explain before proceeding.
   - CA55 agent: rebuild WL agent (`ALLOW_PIN_MISMATCH` not needed after commit); preproc-diff
     of agent core TUs that include `rpc/openamp_rpc.h` (the D1/D2 shim) vs the 67b782e build —
     expected semantically empty (shim = same definitions via `shared/rpc/openamp_rpc_wire.h`);
     `nm` defined+undefined surface identical; existing agent gates green (rsctbl ABI,
     rpc-split, flag-leak). D1/D2's own evidence (client objects byte-identical on drone) is
     corroborating, not substituting.
   - No board deploy needed if both parities hold (no binary delta to test); record evidence.

### PR-E2b (WL switch, .140-gated)
1. CMakeLists: sources `src/soc_platform/{pd_axi_on,rsc_table}.c` -> platform paths (:275-276);
   drop `-I src/soc_platform` (:470). No new defines (logger stays off, ACK=1 already set).
2. Delete all 6 `src/soc_platform/*` files + the dir.
Gates: §4.2 host set (WL flags) + .140 board gate (§4.3). WL CR8 build MUST use
`ENABLE_HIL=ON CR8_CMD_SOURCE=DDS ./compile.sh` (known gotcha).

## 4. Gates

### 4.1 New: `tools/check-openamp-memmap.py` (PR-E0) — rev2 scope (codex findings 1+2)
Same additive-args pattern as check-rsctbl-abi.py (platform copies always checked; product
copies appended while they exist). Four assertion layers; any parse ambiguity = FAIL
(fail-closed, per the flag-leak-gate precedent):

**(a) Literals** —
- cfg: `CFG_VRING0_BASE0_PA=0x43000000`, `CFG_VRING1_BASE0_PA=0x43050000`, SHM0 `0x43200000`,
  `CFG_VRING0_BASE1_PA=0x43100000`, `CFG_VRING1_BASE1_PA=0x43150000`, SHM1 `0x43500000`,
  `VRING_SIZE=0x100000`, `VRING_SHM_SIZE=0x300000`, `CFG_RPMSG_SVCNO=2`,
  `CFG_VRING_CTL_NAME0="43000000.vring-ctl0"`, `CFG_VRING_CTL_NAME1="43100000.vring-ctl1"`;
  `CFG_RPMSG_SVC_NAME2 "rpmsg-logger-0"` exists ONLY inside the `CONFIG_RPMSG_LOGGER` branch;
- rsc_table.h: `CFG_RSCTBL_MEM_PA=0x42f00000` + map size;
- rzv_sdram_layout.h: scratch `0x41700000..0x41800000`, all five sub-windows, logger SHM
  `0x41740000/0x80000`.

**(b) Structural wiring of `rsc_table.c`** (literals alone cannot catch a BASE0/BASE1 swap):
parse `resources_init` and assert, for BOTH the `__GNUC__` and `__ICCARM__` branches:
- exactly 2 table entries; each with `NUM_TABLE_ENTRIES` entries and the offsets initializer
  listing `rproc_mem` then `rpmsg_vdev` (in that order);
- entry 0 vdev uses `VRING_NOTIFYID0` and ONLY `CFG_VRING0_BASE0_PA`/`CFG_VRING1_BASE0_PA`
  (+ `CFG_VRING_ALIGN0`/`CFG_RPMSG_NUM_BUFS0`); entry 1 uses `VRING_NOTIFYID1` and ONLY the
  `*_BASE1_PA`/`ALIGN1`/`NUM_BUFS1` family — no cross-family identifier may appear in the
  other entry;
- vring notifyid fields: entry-0 vrings carry id 0, entry-1 vrings carry id 1.

**(b') Compile-and-inspect oracle (rev3, codex round-2 finding 3)** — the textual parse in
(b) is fail-closed but formatting-brittle; for the `__GNUC__` branch (the one that ships) the
gate ALSO builds `rsc_table.c` with each product's exact flags and inspects the produced
object: dump the `resources_init` initializer bytes (`objdump -s -j` its section / `-t` for
size) and assert the decoded entry-0/entry-1 vring base addresses, align, num-bufs and
notifyids equal the layer-(a) literals in the right order. Compiler-resolved values, immune
to formatting. The textual layer remains for the `__ICCARM__` branch (never compiled here)
and for macro-family hygiene.

**(c) CA55 agent ordering** — in `bridge/agent/core/platform_info.c`, the `vrinfo[]`
initializer maps index 0 -> `CFG_VRING_CTL_NAME0` and index 1 -> `CFG_VRING_CTL_NAME1`
(NAME0 must appear before NAME1 inside the `vrinfo` initializer span), so
`vrinfo[prproc->notify_id]` (rz_rproc.c:218-219) selects the vdev the CR8 table announced.
The UIO name literals embed the base addresses, tying (b) and (c) to the same physical map.

**(d) MPU/cacheability containment — CORE-AWARE (rev3)** — `mpu_region_table.c` contains TWO
different tables; the gate asserts each against its own expected map, never one map for both:
- **core0 table** (the active core: both products build `_RZV_CORE=CR8_0`): region 6 DDR
  cacheable `0x40800000/8MB`; region 10 DDR cacheable ext `0x41000000/8MB`; region 7 DDR
  non-cacheable `0x41800000/8MB`; region 8 RSCTBL+MHU `0x42F00000/8KB` non-cacheable +
  `BSP_MPU_ATTR_S`; region 9 VRING `0x43000000/16MB` non-cacheable + S.
- **core1 table** (pinned as-is, not currently exercised): region 6 DDR cacheable
  `0x41800000/8MB`; region 7 DDR non-cacheable `0x42800000/8MB`; region 10 cacheable ext
  `0x42000000/8MB`; regions 8/9 identical to core0.
- containment cross-checks, applied per table:
  - BOTH tables: `CFG_RSCTBL_MEM_PA` window ⊂ region 8; every vring/SHM literal from (a) ⊂
    region 9 (r8/r9 are shared, so these hold on core0 and core1);
  - **core0 only**: the rzv_sdram_layout scratch window ⊂ region 10 (cacheable — current
    documented truth; consumers do explicit cache maintenance), and the core0 region-7 base
    equals the scratch window END (0x41800000) so the layouts stay adjacent, not overlapping.
    The scratch window is NOT contained in the core1 cacheable map — the gate documents this
    asymmetry; running the OpenAMP/sdram-layout stack on core1 would need its own review.

Phase E does not modify `mpu_region_table.c`; layer (d) makes that an asserted invariant
instead of an assumption, and permanently guards the cacheability boundary the sdram-layout
windows sit on. Purpose overall: (i) cross-copy agreement during the transition; (ii)
afterwards, pins the single source against accidental edits, standing in for the unhosted
third site (Linux DTB) — the gate header documents the DTB dependency explicitly.

### 4.2 Host parity gates (each product switch PR; exact flags from `ninja -t compdb` in each
product's configured `Debug/`)
- **Preproc-diff** (`-E -P`, product flags, before vs after) for every TU whose include set
  changes: drone {main_task_entry.c, sys_init.c, rsc_table.c(old vs canonical),
  consumed platform_info.c, syscalls.c, remote_storage_rpc.c, px4_startup_shim.cpp};
  WL {sys_init.c, rpmsg_demo.c, rsc_table.c, consumed platform_info.c, HilBridge.cpp,
  cr8_openamp_transport.cpp}. Expected deltas: drone = ONLY the rsc_table.c guard+reinit and
  the `CONFIG_RPMSG_LOGGER` define artifact (cfg preproc output otherwise identical) and the
  dead-`__linux__`/prototype platform_info.h delta; WL = ONLY the added dead
  `reinit_resource_table`. Anything else = STOP.
- **Object parity**: `strip --strip-debug` byte-compare for TUs expected identical
  (pd_axi_on.o both products; WL rsc_table.o expected identical-modulo-reinit -> defined-surface
  ⊇ + additive-only {reinit_resource_table}); drone rsc_table.o reviewed as the one
  intentional codegen change (guard + reinit).
- **Final ELF/map**: WL — `reinit_resource_table` GC'd or proven inert; drone — reinit present
  + referenced from the watchdog TU; `rpmsg-logger-0` string PRESENT in drone fw, ABSENT in WL
  fw (existing string gate); no new undefined syms.
- **ABI gates**: check-rsctbl-abi.py (now 2 platform copies after product deletions reduce the
  set — pass remaining product copies while they exist) + check-openamp-memmap.py (all layers).
- **Compile-DB gate (rev2-hardened, codex finding 3)**: from the product's
  `compile_commands.json` (`ninja -t compdb`):
  (i) ZERO compile commands carry `-I<...>/src/soc_platform` (any occurrence = FAIL);
  (ii) for EVERY CR8 TU, derive the dependency list with a SPECIFIED command rewrite (rev3,
  codex round-2 finding 2) — naive "append -M" is wrong (`-c -o <obj>` redirects/dirties
  output). FIELD FINDING (E0 gate run, 2026-06-10): both codex round-3 advisories are REAL in
  the drone compdb — commands are `env CCACHE_DIR=... ccache <compiler> @<rsp> -o ... -c ...`
  and the `.rsp` files are TRANSIENT (ninja deletes them after the build), so a plain
  `ninja -t compdb` yields commands whose `@rsp` silently drops all include dirs. The runner
  MUST generate the DB with `ninja -t compdb -x` (`-x` expands response files inline) and may
  keep the `env`/`ccache` launcher prefix (it forwards to the compiler; rewriting only
  `-o`/`-c` was validated in the E0 gate run). It must still: lex the command (fail-closed on
  un-lexable); fail-closed if an unexpanded `@` arg survives; PRESERVE all
  `-I/-D/-U/-include/-isystem/-imacros/-x` (force-included `FreeRTOSCustomConfig.h` must
  stay; assembler TUs with `-x assembler-with-cpp` are SKIPPED — they cannot include the cfg);
  DROP `-c` and the existing `-o <obj>` pair (and any `-M*` already present); APPEND
  `-E -M -MF <tmpfile> -MT dummy`; run the resulting command. The resulting dep list is the ground
  truth of transitive includes: if it contains `OpenAMP_RPMsg_cfg.h`, the resolved path MUST
  be the platform `bridge/openamp` copy, AND (drone only) the command MUST carry
  `-DCONFIG_RPMSG_LOGGER=1`, AND both `bridge/openamp` and `bridge/runtime` include dirs.
  Same dep-list check pins `rsc_table.h`, `platform_info.h`, `pd_axi_on.h`,
  `rzv_sdram_layout.h` to platform paths. This proves propagation (px4_rzv INTERFACE -> shim
  TUs, link-propagated defs -> syscalls OBJECT) instead of assuming it.
- **rg stale-reference gate (codex finding 6)**: after deletion, `rg -n
  'src/soc_platform|soc_platform/|rzv_sdram_layout\.h|OpenAMP_RPMsg_cfg\.h'` (+ the other
  deleted header names) across the WHOLE product repo — scripts, docs, JSON contracts,
  CMake, CI — with an explicit reviewed allowlist (e.g. historical docs/plans). Catches
  deploy scripts and contract files the compile DB cannot see.
- **Agent unaffected**: rebuild agent (drone preset needs `RZV_DRP_TVM_DIR` override) +
  existing rpc-split/flag-leak/rsctbl gates green; `nm`-level identical agent binary expected
  (no agent source touched in E1/E2b).

### 4.3 Board gates (before merge of each switch PR; backups `.preE1`/`.preE2` of current bins)
- **.141 drone** (the PR-E1 changed paths are boot init + reconnect): md5-verify deploy;
  reboot; agent autostart + RPC endpoint ready; boot RPC ops ~2412 baseline; /fmu/out live
  (vehicle_status ~1.7-1.9 Hz); errors=0. **Reconnect-specific**: `systemctl restart`
  the agent >=3x — each must re-establish (this exercises `reinit_resource_table()` at :686,
  the only drone code-path change). Logger endpoint still announced (CR8 log or
  `dmesg | grep rpmsg`).
- **.140 WL**: md5-verify deploy (DDS+HIL build, sdram ~175K); reboot; remoteproc init OK,
  CR8 `[B2] observed DRIVER_OK` + session entities + `/wl/in/cmd_body`; errors=0; agent
  restart soak >=3x (recovery ON path unchanged but re-proven).

## 5. Rollback
Per-board `.preE*` firmware backups before each deploy; product PRs are single-commit reverts
(CMake + deletions; E2a = gitlink revert). Platform PR-E0 is additive-only (revert = remove
new files). No DTB, no agent binary, no SD-card layout change anywhere in this phase.

## 6. Codex round-1 resolutions (was: open questions)
Round-1 verdict: REQUEST-CHANGES, 6 findings — all incorporated in this rev2:
1. **APPROVED shape:** `reinit_resource_table()` new symbol (vs bool param / product macro).
   rev2 adds the explicit file-scope-guard implementation contract + call-site objdump proof.
2. **PR decomposition:** 3-PR shape kept, plus PR-E2a (WL pin bump isolated — finding 5).
3. **APPROVED (temporary):** `bridge/openamp/` home for `rzv_sdram_layout.h`.
4. **Gate scope (finding 1+2):** literals-only REJECTED — rev2 gate adds structural
   resource-table wiring (entry/notifyid/base-family per entry, both compiler branches),
   agent `vrinfo[]` ordering, and MPU/cacheability containment layers.
5. **WL pin jump (finding 5):** "WL doesn't consume C/D1/D2" was too strong — the WL agent
   core consumes the D1/D2 header shim. rev2: PR-E2a pin-bump-only with CR8 fw md5-unchanged
   + agent preproc/nm parity evidence.
6. **Deletion (finding 6):** allowed with the rg stale-reference gate over scripts/docs/JSON.
7. **Out of scope (re-confirmed):** agent logger re-enablement (CONFIG_RPMSG_LOGGER on the
   agent side) stays out of Phase E.

## 6b. Codex round-2 resolutions (rev3)
Round-2 verdict: REQUEST-CHANGES (2 P1 + 2 P2) — all incorporated:
1. **P1 — MPU gate core-aware:** rev2's single expected map would have FAILED on the real
   file (core1 r6/r7/r10 differ; verified). Layer (d) now asserts core0 and core1 against
   separate expected maps; scratch-containment applies to core0 (the active core,
   `_RZV_CORE=CR8_0`) only; r8/r9 containment asserted on both; the core1 asymmetry is
   documented in the gate.
2. **P1 — `-M` runner specified:** lex + response-file expansion (fail-closed), preserve
   `-I/-D/-include` (incl. force-included `FreeRTOSCustomConfig.h`), drop `-c`/`-o`, append
   `-E -M -MF <tmp> -MT dummy`, run the original compiler binary.
3. **P2 — compile-and-inspect oracle** added as layer (b') for the `__GNUC__` branch
   (objdump of the real `resources_init` initializer bytes under product flags); textual
   parse retained for `__ICCARM__` + macro hygiene.
4. **P2 — E2a include-order claim** restated per-TU, and verified by the same `-M` runner at
   E2a before the parity oracle is trusted.
Round-2 also confirmed: reinit file-scope guard shape correct; no known CR8 restart path
re-enters main without CRT init.

Round-3 verdict: **APPROVE WITH ADVISORIES** (2 P2: `-M` runner must handle non-C/C++ TUs/
`-x`, and launcher prefixes). Both advisories turned out to be LIVE facts in the real drone
compdb (env+ccache launcher, transient `@rsp`) — incorporated into §4.2(ii) with the
validated `ninja -t compdb -x` resolution.

## 7. PR-E0 execution evidence (2026-06-10, host gates — all PASS)
- `check-rsctbl-abi.py` + both product copies: PASS (4 copies agree) after the rsc_table.h
  prototype-block edit.
- `check-openamp-memmap.py`: PASS, 13 copies (platform 6 + drone cfg/rsc.h/rsc.c/sdram + WL
  cfg/rsc.h/rsc.c). Negative tests each FAIL correctly: BASE0/BASE1 swap in rsc_table.c
  (3 findings), core1-r10 wrong base, vrinfo[] order flip, canonical logger define
  un-gated.
- `pd_axi_on.h` / `rzv_sdram_layout.h`: `cmp` byte-identical vs drone originals
  (pd_axi_on.h also == WL copy).
- rsc_table.c compiled OLD vs NEW under BOTH products' exact flags (compdb `-x`-expanded,
  only `-o`/`-c` rewritten): `nm -u` sets IDENTICAL; defined-surface additive-only
  {`reinit_resource_table` T, `rsctbl_copy_init_image` t, `s_rsctbl_initialized` b}
  (WL old's `s_initialized.0` renamed to the file-scope guard). Disassembly + relocs
  reviewed: WL init semantics IDENTICAL (guard -> copy, now factored through the helper);
  drone old=unguarded vs new=guarded is the INTENTIONAL Phase-E delta, completed by the
  `:686 -> reinit_resource_table()` call-site switch in PR-E1.
- `check-rsctbl-init-image.py` (layer b'): PASS on all 4 objects — compiler-level proof the
  resource-table wiring is unchanged by the refactor under both products' flags.

## 8. PR-E1 / E2a / E2b execution evidence (2026-06-10 — PHASE E COMPLETE)
SHAs: platform `5514f49` (E0) -> drone `566ec98` (E1, pins 5514f49) -> WL `0846768` (E2a pin
bump) -> WL `c04b4d4` (E2b). All pushed; both boards left running the Phase-E firmware.

**PR-E1 (drone, .141 gate PASS):**
- per-TU stripped-object parity vs pre-switch build: 98/100 byte-identical; ONLY
  main_task_entry.c (reinit call) + rsc_table.c (E0 shape) differ — the entire header switch
  (cfg + platform_info.h + rsc_table.h + pd_axi_on.h + sdram layout + CONFIG_RPMSG_LOGGER=1)
  is preproc-neutral on every other TU.
- ELF: `init_resource_table` called once (watchdog boot), `reinit_resource_table` once
  (reconnect), no other callers; rpmsg-logger-0 string present; logger define on all 5
  cfg-including TUs (compile-DB -M gate, 113 TUs); zero soc_platform refs; rg sweep clean.
- Board: fw 58fd0bc0/26475925 (backup .preE1); boot RPC ops **2412 == baseline**; /fmu=51;
  vehicle_status 1.746 Hz; recovery OFF (legacy); 0 real errors (the single grep hit is a
  `send_fail=0` stats line); **3/3 agent-restart reconnects** (the changed path) — each
  re-established RPC + /fmu=51.

**PR-E2a (WL pin bump 67b782e -> 5514f49):**
- CR8 (DDS+HIL): `ninja: no work to do` across the bump — the ninja dependency DB itself
  proves no WL TU depends on any changed platform file; fw md5 UNCHANGED (2b62b56b ==
  .140-gated Phase B firmware). Nested Micro-XRCE-DDS-Client submodule cloned cleanly.
- Agent rebuilt at the new pin: `nm -D` defined + undefined surfaces IDENTICAL; in-build
  gates green. Crossed D1/D2 shim is ABI-gated by check-rpc-wire-abi.py.

**PR-E2b (WL switch, .140 gate PASS):**
- per-TU parity: 100/101 byte-identical; only rsc_table.c differs (E0 shape); pd_axi_on.o
  byte-identical across the path move. NOTE for future runs: ninja leaves STALE objects at
  the old paths — compare against the paths in build.ninja, not a bare find.
- ELF: init called exactly once from sys_init **via an ITCM long-branch veneer**
  (`__init_resource_table_veneer` — grep for direct `bl` misses it); reinit GC-discarded;
  logger string ABSENT; init-image gate PASS; compile-DB -M gate 101 TUs PASS (logger NOT
  defined); stale-ref sweep clean (only the explanatory CMake comment).
- Board: fw f958a8a7/dca3fecd (backup .preE2b); reboot -> remoteproc init OK, recovery ON,
  WLC1 session + datareader, /wl=1, 0 errors; **3/3 agent-restart soak** (barrier_err=0).

Result: per-product `src/soc_platform/` is GONE in both products; the OpenAMP memory map,
resource table, cfg, platform_info.h, pd_axi_on and the SDRAM scratch layout are
single-source in the platform, guarded by check-openamp-memmap.py + check-rsctbl-abi.py +
check-rsctbl-init-image.py.
