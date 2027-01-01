# Firmware #4 — agent core/plugin split: move PX4 RPC server out of core (plan, codex-APPROVED)

> **STATUS: codex APPROVED (2026-06-08) with 2 required changes (folded in below).** Confirmed: the
> core/plugin cut is right (keep `is_rpc_message` + `core/rpc/openamp_rpc.h` in core — channel-0 demux is
> shared infra; do NOT gate `is_rpc_message`, only the handler lifecycle/enqueue); hook takes
> `struct rpmsg_endpoint*` (fwd-decl, not `void*`); do it NOW (product #3 will freeze the "core neutral"
> contract); `cr8_log_reader` is a separate tool (leave); `rsc_table`/reset_epoch/transport_policy stay
> core. Required changes:
> 1. **Do NOT rely on static-archive lucky-pull for strong-hook override.** Link `agent_plugin_drone`
>    with `--whole-archive` (forces its objects — incl. the moved RPC server + param_converter — into the
>    drone binary so the strong hooks beat the weak no-ops), AND add a **post-build `nm` gate**: the drone
>    `CustomXRCEAgent` MUST contain `px4_openamp_rpc_server_init_async` + `px4_param_converter::` symbols;
>    the WL binary MUST NOT contain any `px4_openamp_rpc_server` / `param_converter` / `PX4_RPC` symbol.
> 2. **Tri-state `enqueue` contract:** `bool agent_plugin_rpc_enqueue(...)` — `true` = message
>    consumed/handled (weak no-op returns `true` → silently drops a stray RPC-magic frame on a no-RPC
>    product); `false` = RPC plugin present but enqueue failed. Core logs the error ONLY on `false`.

## Why
The XRCE agent is already unified (core + per-product plugins, `bridge/agent/`), and the AI camera
pipeline is already in `agent_plugin_drone` (not core). But `CustomXRCEAgent_core` STILL compiles two
PX4/drone-specific translation units unconditionally (`CMakeLists.txt:154-155`):
- `core/px4_openamp_rpc_server.cpp` — the PX4 RPC *server* (file/socket/clock/reboot handler dispatch +
  async worker pool).
- `core/param_converter.cpp` — PX4 `.params` ↔ BSON conversion, used **only** by the RPC server.

WL has no PX4 and its CR8 never creates the RPC service (`wl_xrce_contract.json`: "rpmsg-service-0 (RPC,
not created on CR8 in wl build)"), so WL's agent carries this code as dead weight, and the core violates
its own rule ("core must never be product-specific"; `agent_plugin.h`). #4 moves the RPC *server* to the
drone plugin behind the existing weak-hook mechanism, making the core truly product-neutral (matters for
a 3rd product — arm/hand). The AI camera is NOT in scope (already pluginized).

## Measured boundary (verified)
- **Stays in core (product-neutral transport + protocol):**
  - The channel-0 transport: `thread_comm_rpc`, `rpdev_rpc` — and note the channel-0 vdev is **SHARED**
    with UXRCE (`rpdev_uxrce = rpdev_rpc`), so the transport thread is shared infra, not drone-only.
  - `is_rpc_message()` (custom_agent.cpp:759) — magic-based RX demux on the shared endpoint.
  - `core/rpc/openamp_rpc.h` — the RPC wire-format ABI (`PX4_RPC_MAGIC`, `px4_rpc_header`, 24-byte
    static_asserts; the cross-core contract). Neutral protocol def; harmless in core.
- **Moves to `agent_plugin_drone` (PX4-specific):** `px4_openamp_rpc_server.cpp` + `param_converter.cpp`.
- **Core → server coupling = exactly 3 call sites in `custom_agent.cpp`:**
  - `:1561` `px4_openamp_rpc_server_init_async()` → `g_async_worker.init()` (start RPC worker pool), in init.
  - `:787`  `px4_openamp_rpc_server_enqueue(ept,data,len)` — in the RX path, only after `is_rpc_message()`.
  - `:1678` `px4_openamp_rpc_server_shutdown_async()` — in fini.
  Plus `#include "px4_openamp_rpc_server.h"` (:39).
- `param_converter` has NO caller outside `px4_openamp_rpc_server.cpp` → moves with it cleanly.

## Proposed split (uses the established weak-hook + agent_plugin_noop pattern)
1. **`agent_plugin.h`** — add 3 hooks (forward-declare `struct rpmsg_endpoint;` — pointer only, no OpenAMP
   include; keeps the header product-macro-free per its RULE):
   - `bool agent_plugin_rpc_init(void)` — start the product RPC server. Weak no-op returns `true` (no
     server, proceed). Drone → `px4_openamp_rpc_server_init_async()`.
   - `bool agent_plugin_rpc_enqueue(struct rpmsg_endpoint*, const void*, size_t)` — hand an RPC-magic frame
     to the product server. **Tri-state:** `true` = consumed/handled, `false` = RPC plugin present but
     enqueue failed. Weak no-op returns `true` (silently drop a stray RPC frame on a no-RPC product). Core
     logs the "RPC enqueue failed" error ONLY when the hook returns `false`. Drone →
     `px4_openamp_rpc_server_enqueue()` (returns its existing bool).
   - `void agent_plugin_rpc_shutdown(void)` — weak no-op. Drone → `px4_openamp_rpc_server_shutdown_async()`.
2. **`agent_plugin_noop.c`** — 3 weak impls as above.
3. **`plugins/drone/agent_plugin_drone.cpp`** — 3 strong impls calling the px4 RPC server (and
   `#include "px4_openamp_rpc_server.h"` here, not in core).
4. **`core/custom_agent.cpp`** — replace the 3 direct calls with the hooks; drop the px4 server include.
   `is_rpc_message()` + `openamp_rpc.h` stay (neutral).
5. **`CMakeLists.txt`** — remove `px4_openamp_rpc_server.cpp` + `param_converter.cpp` from
   `CustomXRCEAgent_core` (154-155).
6. **`cmake/preset-drone.cmake`** — add both .cpp to the `agent_plugin_drone` source list, and wrap the
   plugin in `--whole-archive` on the executable link (so the strong RPC hooks + moved TUs are guaranteed
   present, not subject to archive-member selection). (WL preset: nothing — `agent_plugin_wl` already
   RPC-free; it just stops inheriting the symbols via core.)
7. **`bridge/agent/CMakeLists.txt` (or a tools/ gate)** — post-build `nm` assertion (Codex #1):
   - drone `CustomXRCEAgent`: `nm -C` MUST list `px4_openamp_rpc_server_init_async` and a
     `px4_param_converter::` symbol (proves the strong hook + moved TUs linked, weak no-op did NOT win).
   - WL `CustomXRCEAgent`: `nm -C` MUST NOT list any `px4_openamp_rpc_server` / `param_converter` / `PX4_RPC`
     symbol. Build fails on violation. Pair with a source `rg` gate (no `px4_`/`PX4_RPC`/`param_converter`
     refs reachable from the WL-selected core/plugin set).

## Behavior (why this is low-risk)
- **Drone: byte-for-byte identical runtime** — same RPC server, same call order, just reached through a
  strong hook the drone plugin already gets pulled for (it provides the existing 4 hooks too).
- **WL: removes dead code** — `px4_openamp_rpc_server` + `param_converter` are no longer linked; the weak
  RPC hooks no-op. WL agent was never handling RPC.
- No wire-ABI change (`openamp_rpc.h` untouched), no DDS/type-hash change.

## Migration sequence (lockstep, DUAL board gate)
1. **Platform PR** (single repo — all changes are in `bridge/agent`): hooks + noop + drone plugin impls +
   move the 2 .cpp core→drone-plugin + CMake. Build both presets:
   `RZV2H_PRODUCT=drone` and `RZV2H_PRODUCT=wl` (compile-verify core has NO px4 RPC/param symbols;
   `nm` the WL core/exe to assert `px4_openamp_rpc_server_*` / `px4_param_converter::` are absent).
2. **Drone board gate (.141, props off):** deploy agent; RPC must still work — PX4 param load + `.ulog`
   logger over RPC (file open/write), `/fmu` topics live. (The agent does V4L2/DRP-AI too; confirm AI
   camera unaffected.)
3. **WL board gate (.140):** deploy agent; transport-only — `/wl/in/cmd_body` DDS bridge + chassis topics;
   confirm agent runs with the weak RPC no-ops (no regression, no spurious RPC errors). ⚠️ WL has the
   known DDS rendezvous race ([[project_wl_dds_rendezvous_bug]]) — distinguish a rendezvous miss from a
   #4 regression (this change does not touch the DDS/transport path).
4. Products only re-pin the platform SHA (no product-repo source change). Rollback = revert the platform
   PR + re-pin.

## Open questions for codex
1. **Boundary**: is "transport + `is_rpc_message` + `openamp_rpc.h` stay core; server + param move to drone
   plugin" the right cut, given the channel-0 vdev is shared with UXRCE? Or should `is_rpc_message` also be
   gated (it's a tiny magic check; leaving it core means WL still demuxes a never-arriving RPC frame)?
2. **`agent_plugin_rpc_enqueue` weak return**: `true` (silently drop on a no-RPC product) vs `false`
   (let core log the existing "RPC enqueue failed")? On WL no RPC frame should ever arrive; which is the
   safer contract?
3. **Hook signature**: `struct rpmsg_endpoint*` forward-declared in `agent_plugin.h` — acceptable, or
   should the enqueue hook take `void*` to keep the header fully OpenAMP-agnostic?
4. **Linker**: confirm the drone plugin's strong RPC hooks reliably override the weak core no-ops (the
   plugin TU is already pulled for the existing hooks; the new ones ride along). Any `--gc-sections` /
   archive-member risk that could drop a strong hook and silently fall back to the weak no-op?
5. **Is it worth doing now** vs deferring until product #3 exists? (It's low-risk + architecturally
   correct, but it touches the IPC-critical `custom_agent.cpp` and needs a dual board gate.)
6. Any other product-specific residue in core I should fold into the same split (e.g. `cr8_log_reader.c`,
   `param_converter.hpp` consumers, drone-specific constants in `custom_agent.cpp`)?
