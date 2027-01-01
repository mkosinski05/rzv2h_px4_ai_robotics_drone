# rzv2h-platform — CR8/CA55 source-layout & shared-infra migration plan

**Status:** DESIGN / PLANNING ONLY (2026-06-10, **rev2 — codex review incorporated**). No files move
and no CMake changes as part of this doc. Each phase is its own gated PR (design → codex → host
parity → board gate → commit), executed one product at a time.

**Codex steer (2026-06-10): APPROVE direction, REQUEST-CHANGES on scope/phasing.** Core correction:
**do NOT turn a source-layout cleanup into a forced migration of CR8 paths that already run fine.**
Concretely (all incorporated below):
- **Keep `bridge/agent`, `bridge/runtime`, `bridge/openamp` as the CANONICAL location for running
  code.** Only ADD new dirs (`third_party/Micro-XRCE-DDS-Client`, `cr8/dds/`, `cr8/rpc/`,
  `cr8/debug/`, `shared/rpc/`) for NEW shared code. Moving a working CR8 `.c`/`.h` forces every
  product to change CMake + bump pin + board-gate, and shims perturb object/debug paths — not worth
  it for aesthetics. **The `bridge/`→`ca55/`+`cr8/` rename is DEFERRED INDEFINITELY (cosmetic only;
  do only if a concrete technical benefit appears, never for tidiness).**
- **Reorder by risk gradient:** byte-identical / near-identical warm-ups FIRST; flight-critical
  `soc_platform` last and SPLIT.
- **eProsima pin = vendor bookkeeping** (platform owns a canonical pin for arm/hand), NOT a "low-risk
  integration" — platform builds no target from it, so it proves nothing until a consumer switches.
  Use a **parallel pin** (WL keeps its own submodule); nested `WL→platform→Client` only on a real
  WL-switch PR with full ExternalProject/cache/artifact gates.
- **RPC needs a real ABI gate** (`check-rpc-wire-abi.py`), not just a compile gate.
- **`soc_platform` split** into ABI/layout vs init/API; `rzv_sdram_layout.h` is NOT drone-only.

## Why (roadmap context)

`rzv2h-platform` is the canonical owner of shared CA55/Linux + CR8/FreeRTOS infrastructure across
the RZ/V2H product family. The roadmap includes **future products — a 6-DOF arm and a dexterous
hand** — beyond the current drone (PX4) and wheel-legged robot (WL). So platform should own:
- **vendor pins** (eProsima Micro-XRCE-DDS-Client/Agent) — future products must not re-clone/re-pin;
- **reusable CR8 support code** (OpenAMP transport plumbing, RPC-backed remote storage, RTT debug);
while **product-specific control/session logic stays product-local** until a *second* real consumer
proves it reusable (no speculative abstraction for one consumer — see the DDS transport case).

## Current layout (measured 2026-06-10) — the boundary is muddy

- **CA55/Linux:** `app/**`, `bridge/agent/**` (+ `third_party/Micro-XRCE-DDS-Agent`).
- **CR8/FreeRTOS:** `bridge/runtime/**` (rzv2_rproc, syscalls, platform_info, mpu_region_table,
  hal_entry), `bridge/openamp/**` (rsc_table.h, OpenAMP cfg), `freertos-port/**`.
- **Problem:** `bridge/` mixes CA55 agent and CR8 runtime → the CA55↔CR8 split is not obvious from
  the tree.

## Layout: ADD-ONLY for new shared code; existing `bridge/*` stays put

The running CR8/CA55 code keeps its current home — products compile fixed paths
(`src/rzv2h-platform/bridge/...`) and pin platform by gitlink (drone @ `362b384`, WL @ `739ad1d`).
We do **not** move those. New shared code lands in NEW directories:

```text
rzv2h-platform/
  bridge/                 # CANONICAL — stays as-is (do NOT move/rename)
    agent/   ...          #   CA55 agent (+ contracts/)
    runtime/ ...          #   CR8 runtime (rzv2_rproc, syscalls, platform_info, mpu_region_table, hal_entry)
    openamp/ ...          #   CR8 OpenAMP (rsc_table.h, OpenAMP_RPMsg_cfg)
  freertos-port/          # CANONICAL — stays
  third_party/
    Micro-XRCE-DDS-Agent
    Micro-XRCE-DDS-Client # ← NEW: canonical vendor pin (Phase C)
  cr8/                    # ← NEW dirs hold only NEW shared code
    dds/                  #   micro_xrce_client.cmake helper (+ future shared DDS plumbing)
    rpc/                  #   CR8 RPC client (Phase D)
    debug/                #   segger_rtt/, rzv2h_cr8_debug.h (Phases A/B)
  shared/
    rpc/                  #   C/C++-compatible RPC wire ABI header (Phase D)
```

**The `bridge/`→`ca55/`+`cr8/` reorganization is DEFERRED INDEFINITELY** — cosmetic; only revisit if
a concrete technical benefit (not tidiness) appears. The `ca55/` tree above is aspirational, not
scheduled.

**Migration rule (for the ADD-then-consume phases below):** add the new shared location, switch ONE
product at a time (CMake path + pin bump + board gate), prove parity, keep a compatibility shim only
where it does not perturb the object. Never a flag-day. The `compile.sh` submodule-update gotcha
applies (stage the new gitlink before building, verify the compile DB uses the new path).

Phases are ordered by RISK (codex): zero-risk warm-ups first, flight-critical `soc_platform` last
and split. Each is an independent gated PR; none is started.

## Phase A — `common_utils.h` → platform (zero-risk warm-up, do FIRST)

drone and WL `common_utils.h` are **byte-identical**. Add it to platform under `cr8/debug/` as
**`rzv2h_cr8_debug.h`** (clearer long-term name); keep `common_utils.h` as a thin **compatibility
shim** (`#include "…/rzv2h_cr8_debug.h"`) during migration so no product source changes beyond the
include root. Gate: header-only, so each product's preprocessed TU + object are unchanged
(byte-identical), + a build on both. Lowest-risk way to exercise the add-then-consume flow.

## Phase B — SEGGER RTT → platform (near-zero-risk warm-up)

drone vs WL `SEGGER_RTT_printf.c` differ by **exactly one line** (`(void)NumDigits;` in WL, an
unused-arg suppression — harmless either way). Normalize to one copy, add under
`cr8/debug/segger_rtt/`. Products consume after an **object/symbol parity** gate (stripped archive
identical modulo the one normalized line) + build on both.

## Phase C — eProsima `Micro-XRCE-DDS-Client` vendor pin → platform (vendor bookkeeping, NOT integration)

This is **vendor bookkeeping**, not a runtime integration: platform builds no target from the
submodule, so adding it proves nothing at runtime until a consumer switches. Value = arm/hand clone
platform and inherit a canonical pinned client.

- Add the client to platform as a submodule at the **exact WL SHA `0840e720cfbad44cfd5c115d267f509b49048142`**
  (eProsima v3.0.1), path `third_party/Micro-XRCE-DDS-Client`. Add a CMake helper
  **`cr8/dds/micro_xrce_client.cmake`** exporting the source path + build defaults.
- **Parallel pin (codex):** WL KEEPS its own submodule for now. Do NOT nest `WL → platform → Client`
  yet — the nested path is only worth it on a real WL-switch PR.
- **WL-switch (separate, later, optional) gates:** SHA parity old==new gitlink; no stale hard-coded
  WL path in CMake/docs/contracts; clean `Debug/xrce_client*` reconfigure (the `ExternalProject_Add`
  at WL `CMakeLists.txt:114` caches the OLD absolute src path → a path change without a clean
  reconfigure silently tests the OLD artifact); **archive/symbol parity** for
  `libmicroxrcedds_client.a` + `libmicrocdr.a` (`ar t` + `nm -g`, ideally stripped-archive parity);
  update the contract drift tooling (`shared/contracts/wl_xrce_contract.json:56` resolves
  `UXR_CONFIG_CUSTOM_TRANSPORT_MTU` against `Micro-XRCE-DDS-Client/CMakeLists.txt`); `.140` runtime
  (cold boot, `/wl/in/cmd_body`, reconnect/agent soak) — required but NOT sufficient alone.

## Phase D — CR8 RPC: wire-ABI split NOW (D1/D2), client move DEFERRED (D3/D4)

**Codex 2026-06-10: APPROVE D1/D2 (wire header + shims + ABI gate, NO source move); REQUEST-CHANGES
on the full client move.** The full `src/rpc/*` → `cr8/rpc/` move conflicts with this plan's own
add-only rule AND the client is not generic: `openamp_rpc_client.c` depends on PX4 globals
(`rpmsg_ept`, `px4_openamp_transport_lock/unlock`, `is_rpmsg_ept_ready`); `remote_storage_rpc.c`
mixes generic FS RPC with PX4 logging policy, the logger stream channel, `.ulg` session
open/close, and the shared-SDRAM logger ABI (`rzv_sdram_layout.h`, `rpmsg_ept_logger`, `LOG_STREAM_*`).
Moving either without a hook API / FS-logger split is path churn on the flight boot path.

**Revised phasing:**
- **D1 (now):** add `shared/rpc/openamp_rpc_wire.h` as the single C/C++ source of truth; make the
  drone CR8 C header (`src/rpc/openamp_rpc.h`) and the platform CA55 C++ header
  (`bridge/agent/core/rpc/openamp_rpc.h`) thin shims that include it. Both headers are PURE wire ABI
  today (magic + 3 enums + packed `px4_rpc_header`, no prototypes) and ALREADY agree, so this just
  unifies the source. The wire header must NOT use the non-portable `enum E : uint16_t` base (the
  drone header does) — use plain enums (values preserved) + the `uint16_t` struct fields for storage;
  `_Static_assert` (C) / `static_assert` (C++) guarded by `__cplusplus`; keep `#pragma pack(push,1)`.
- **D2 (now):** add `tools/check-rpc-wire-abi.py` — compile C and C++ probes including the wire
  header and assert: `PX4_RPC_MAGIC==0x52504330`, every category/socket_op/fs_op value, `sizeof==24`,
  `alignof`, `offsetof` of every field, field widths, packing, under BOTH compile modes. Also assert
  RPMsg payload invariants (`FS_WRITE_MAX_CHUNK` within the RPMsg budget; logger stream limits when
  D4 lands) and the documented little-endian assumption. (Historical drift: a WL variant once used
  `uint32_t category/opcode` + magic `0x87654321` — the gate exists to prevent recurrence.)
- **D3 (later):** move `openamp_rpc_client.c` only after a hook API for the PX4 transport globals
  (or an explicit documented legacy-symbol decision).
- **D4 (later):** split `remote_storage_rpc.c` (FS core vs logger SHM/session/PX4 policy), then move
  the FS core; the gate must then also cover the logger-stream + SDRAM-layout ABI, not just `px4_rpc_header`.

### (deferred D3/D4 detail — original move plan, retained)

RPC-backed file I/O (CR8 has no MMC/FS; delegates to CA55 over RPMsg) is an **RZ/V2H architectural
capability, not drone-only** — arm/hand will need it. Today only the drone has `src/rpc/`
(`openamp_rpc_client.c`, `openamp_rpc_client.h`, `openamp_rpc.h`, `remote_storage_rpc.c`,
`remote_storage_rpc_async.h`); WL has none.

- **Step D1 — split a C/C++-compatible wire ABI header `shared/rpc/openamp_rpc_wire.h`.** The
  platform header `bridge/agent/core/rpc/openamp_rpc.h` is C++-centric (`<cstdint>`, `static_assert`);
  the drone CR8 client header `src/rpc/openamp_rpc.h` is C (`PX4_RPC_MAGIC 0x52504330`,
  `struct px4_rpc_header`). The wire header must compile under both C and C++ (`__cplusplus`-guarded
  asserts) and be ABI-identical to BOTH existing headers.
- **ABI GATE (new) — `tools/check-rpc-wire-abi.py`** (not just a compile gate): compile tiny C and
  C++ probes against (a) the old CA55 C++ header, (b) the old CR8 C header, (c) the new shared wire
  header; emit + compare `PX4_RPC_MAGIC`, every opcode value, `sizeof(px4_rpc_header)==24`,
  `offsetof` of every field, and struct packing/alignment. All three must agree byte-for-byte.
- **Step D2 — move the CR8 client sources** to `cr8/rpc/` behind capability flags. Split the
  capability (codex): **`CONFIG_CR8_RPC_CLIENT`** = the transport/client layer (covers socket/logger
  stream too, not just storage); **`CONFIG_CR8_RPC_REMOTE_STORAGE`** = the FS layer on top. Drone
  sets both ON; arm/hand opt-in. The CA55 server stays agent/plugin-side; `px4_openamp_rpc_server`
  keeps its legacy name for now but the doc notes it is **NOT product-neutral** (rename when a 2nd
  consumer lands).
- Gates: the ABI gate above; C+C++ compile; drone `.141` RPC file-I/O parity (~2412 boot RPC ops,
  param-load, `.ulog`); object/symbol parity of the moved client.

## Phase E — `soc_platform` (flight-critical; SPLIT into ABI/layout vs init/API)

Platform already owns parts (`bridge/openamp`, `bridge/runtime`; `platform_info.c` de-duped in W2).
Product `src/soc_platform` copies still drift. Codex: **split, do NOT lump**:

- **Phase E1 — ABI / memory-layout (highest risk; do last or never):** `rsc_table.{c,h}`,
  `OpenAMP_RPMsg_cfg.h`, **`rzv_sdram_layout.h`**, vring/SHM addresses, UIO names.
  **`rzv_sdram_layout.h` is NOT drone-only** — the CA55 agent includes it for the logger SHM
  fast-path (`bridge/agent/core/custom_agent.cpp`) AND the drone CR8 remote-storage client includes
  it (`src/rpc/remote_storage_rpc.c:14`). Any change needs a **memory-map invariant gate** spanning
  CR8 cfg/rsc_table, CA55 agent rsc_table/platform_info, and board/systemd/DTB names (the
  shared-DRAM addresses that 3+ places must agree on), on top of `tools/check-rsctbl-abi.py`.
- **Phase E2 — init / API code (lower risk):** `pd_axi_on.*`, `platform_info.h`. Merge a
  capability-gated superset (W2 pattern), switch ONE product at a time.
- **Required gates (both):** preprocessed-TU diff (exact CR8 flags, `__linux__` undefined);
  object/symbol parity where applicable; `tools/check-rsctbl-abi.py`; compile-DB path checks (new
  path consumed, old absent, gitlink staged — the `compile.sh` gotcha); board gates `.141` + `.140`.

## Out of scope / deferred

- **WL DDS transport + session** (`cr8_openamp_transport.*`, `cr8_dds_session.*`) stay **WL-local**.
  Transport is coupled to WL `HilBridge`, `cmd_ingress_reset_jump_seq()`, session first-sample reset,
  endpoint policy (`rpmsg-service-1`/`0x0`), WL topic/session constants. Hook-decoupling is deferred
  until a 2nd real CR8 DDS consumer exists to validate the API (no speculative generality).
- **`bridge/` → `ca55/`+`cr8/` reorganization: DEFERRED INDEFINITELY (cosmetic).** Running code keeps
  its `bridge/...` home; only NEW shared code uses the new dirs. Revisit only for a concrete
  technical benefit, never for tidiness.
