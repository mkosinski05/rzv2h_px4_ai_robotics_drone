# CR8 DDS-client move (WL → platform) — scoping + coupling findings

**STATUS (2026-06-12 EOD): B0+B1+B2 MERGED (mỗi phase codex-reviewed; B1 merge e9856d6,
B2 merge 17172c7 + WL cf39523). Platform cr8/dds owns transport + session engine; WL keeps
strong config + CmdBody adapter permanently — see cr8/dds/README.md for the ownership
table + engine policies. B3 cleanup EXECUTED same day (bench-QoS checker assert,
configurable entity timeout, unmatched-drop policy, ADR-004 FirmwareCaps defer, docs).
Everything below is the historical design/findings record.**

**(historical) Status:** SUPERSEDED by the user-steered split (2026-06-10) — see "DIRECTION CORRECTED" below and
`docs/cr8-platform-source-layout-plan.md` (Phase 1). Net position: platform owns the eProsima vendor
pin NOW (future arm/hand); WL transport+session stay product-local (Phase B deferred to a 2nd
consumer). Codex round-1 (REQUEST-CHANGES) findings are retained as the gate set for the eventual
WL-switch PR. Planning only — no file moves / CMake changes yet.

**Codex findings (2026-06-10):**
- *Value/timing:* nested submodule `WL → platform → Client` for ONE consumer adds clone/CI/build
  complexity without real reuse. Defer entire move, OR platform adds a future pin but WL keeps
  consuming its own (no nested path) until consumer #2.
- *Gate too light:* WL builds the client via `ExternalProject_Add` (CMakeLists.txt:114, src hard-coded
  :108). The `Debug/xrce_client*` cache/stamp stores the OLD absolute path → changing the path
  without a clean rebuild can silently test the OLD artifact. Gate MUST wipe/rebuild
  `Debug/xrce_client*` and assert `CMakeCache.txt`/`source_dirinfo.txt` no longer contain the old
  path; compare `libmicroxrcedds_client.a`+`libmicrocdr.a` before/after (`ar t`+`nm -g`, ideally
  stripped-archive parity) to prove no path-dependent build delta; keep the EXACT client SHA
  `0840e72`, prove old==new gitlink.
- *Contract drift (silent break):* `shared/contracts/wl_xrce_contract.json:56` resolves
  `UXR_CONFIG_CUSTOM_TRANSPORT_MTU` against `Micro-XRCE-DDS-Client/CMakeLists.txt` (other constants
  → WL-local files). Moving the client without updating the path-resolver/drift-checker → `.140`
  runtime won't catch a stale contract. Any move MUST update the drift tooling + `.gitmodules` +
  README/compile comments.
- *Phase B coupling is NOT shallow:* transport depends on `GetOpenAmpDevice/GetOpenAmpPlatform`,
  endpoint policy (`rpmsg-service-1`/`0x0`), HilBridge teardown ordering (HilBridge.cpp:204), and
  `open()` resets ingress+session state (cr8_openamp_transport.cpp:353) — not just 2 callbacks.
  Without a 2nd consumer the hook API is guesswork. Defer.
- *Cleaner factoring (if platform must own the pin now):* add a platform CMake helper / path-contract
  that WL includes, but keep transport+session (and arguably the submodule) in WL. Do NOT do Phase B.

**DIRECTION CORRECTED (2026-06-10, user steer — supersedes the "defer whole move" line above).**
The roadmap includes future RZ/V2H products (6-DOF arm, dexterous hand), so platform SHOULD become
the canonical owner of the **vendor pin** now — but NOT the WL-specific transport/session. Split:

- **Take platform ownership of the eProsima `Micro-XRCE-DDS-Client` vendor pin NOW** (so arm/hand
  don't re-clone/re-pin). Add it to platform at the exact WL SHA
  `0840e720cfbad44cfd5c115d267f509b49048142` + a `cr8/dds/micro_xrce_client.cmake` helper. **WL
  consumption of the platform path is a SEPARATE later PR** (with the full gates below). This is
  Phase 1 of the layout plan — see `docs/cr8-platform-source-layout-plan.md`.
- **Keep `cr8_openamp_transport.*` + `cr8_dds_session.*` WL-local.** They are coupled to WL
  `HilBridge`, `cmd_ingress_reset_jump_seq()`, session first-sample reset, endpoint policy, and WL
  topic/session constants. The transport-decoupling (hook API) is the deferred **Phase B**, waiting
  for a 2nd real CR8 DDS consumer to validate the API — codex was right that the coupling is NOT
  shallow (GetOpenAmpDevice/Platform, rpmsg-service-1/0x0 policy, HilBridge teardown, open()-resets).

**Gates for the eventual WL-switch PR (codex round-1, all retained):** source SHA parity old==new;
no stale hard-coded WL path in CMake/docs/contracts; clean `Debug/xrce_client*` reconfigure (the
ExternalProject caches absolute source paths); archive/symbol parity for `libmicroxrcedds_client.a`
and `libmicrocdr.a`; update the `wl_xrce_contract.json` path-resolver/drift-checker; `.140` runtime
gate (cold boot, `/wl/in/cmd_body`, reconnect/agent soak) — required but NOT sufficient alone.

---

The "move the CR8 Micro-XRCE-DDS-Client to platform" task is
NOT a drone↔WL de-dup (drone uses PX4's `uxrce_dds_client` module; only WL has the standalone CR8
client). It is a **relocation for platform ownership + future arm/hand reuse**, and the exploration
shows it is bigger than "move 2 files + a submodule."

## Topology (measured 2026-06-10)

- **WL** `src/app/drivers/cr8_dds_client/`:
  - `cr8_dds_session.{cpp,h}` (427+37 L) — **WL-specific** (18 hits: `/wl/in/cmd_body`, WLC1,
    motor). Sets up WL's DDS topics. NOT shareable.
  - `cr8_openamp_transport.{cpp,h}` (498+66 L) — 0 keyword hits, BUT **coupled to WL** by symbol:
    calls `cmd_ingress_reset_jump_seq()` (`../hil/cmd_ingress.h`, WL HIL) and
    `cr8_dds_session_reset_first_sample()` (WL session); teardown ordering is tied to `HilBridge`
    (WL's vdev-0 owner). **Not generic as-is.**
  - `Micro-XRCE-DDS-Client/` — eProsima submodule, `https://github.com/eProsima/Micro-XRCE-DDS-Client.git`,
    CMake says **v3.0.1**, HEAD `0840e72`. Vendored third-party; no WL coupling.
- **drone**: CR8 DDS = PX4 `px4/src/modules/uxrce_dds_client` (inside PX4). Does NOT use this client.
- **platform**: has `third_party/Micro-XRCE-DDS-Agent` (CA55 agent side) only; no CR8 DDS client yet.

## Why this is not a clean lift-and-shift

1. **Single consumer today.** Only WL compiles the standalone CR8 client. The "shared platform
   library" benefit is hypothetical until arm/hand exist. Designing a decoupling abstraction for
   one consumer risks getting it wrong (speculative generality).
2. **Transport is WL-coupled.** To make `cr8_openamp_transport` a platform-shared component, the two
   WL back-calls (`cmd_ingress_reset_jump_seq`, `cr8_dds_session_reset_first_sample`) must be
   inverted behind hooks (weak symbols / registered callbacks — like the #4 agent core/plugin
   split). That's a refactor, not a move, and its API can only be validated by one consumer now.
3. **Nested git submodule.** Moving `Micro-XRCE-DDS-Client` from WL's git into platform's git makes
   it a platform submodule; WL then reaches it transitively (WL → rzv2h-platform → Micro-XRCE-DDS-Client).
   Nested submodule init/pinning works but adds CI/clone complexity.

## Proposed phasing

- **Phase A (clean, low-risk, real value): move the `Micro-XRCE-DDS-Client` submodule → platform.**
  Platform owns the pinned eProsima client (e.g. `third_party/Micro-XRCE-DDS-Client` or
  `bridge/dds_client/Micro-XRCE-DDS-Client`); WL references it via the nested platform submodule and
  drops its own `.gitmodules` entry. WL CMake points the XRCE build at the platform path. The WL
  transport + session stay in WL. Gate: WL `.140` DDS session still builds+runs (the eProsima source
  is byte-identical; only its location moves). Real benefit: platform owns the canonical pinned DDS
  client version for all current/future CR8 products.
- **Phase B (defer): decouple + move `cr8_openamp_transport` to platform** behind hooks for
  `cmd_ingress`/`session-reset`. Defer until a 2nd CR8 DDS consumer (arm/hand) exists to validate
  the hook API. `cr8_dds_session` stays product-specific permanently.

## Open questions for codex
1. Phase A worth doing now (single consumer = WL), or defer the entire move until arm/hand exist?
   Is platform-owning a pinned eProsima submodule with one consumer premature, or good hygiene?
2. Nested submodule (WL → platform → Micro-XRCE-DDS-Client): acceptable, or prefer WL keep its own
   submodule and platform add a *separate* pin (duplicate submodule, no nesting) until a 2nd consumer?
3. Phase B transport decoupling: agree it's speculative-for-one-consumer and should wait? Or is the
   `cmd_ingress`/`session-reset` coupling shallow enough to invert cleanly now?
4. Gate for Phase A: is "WL .140 DDS session builds + cold-boot + /wl/in/cmd_body + 10× soak" enough,
   given the eProsima source bytes don't change (only the submodule path)?

## OWNER STEER 2026-06-12 — Phase B UN-DEFERRED (move transport+session to platform)

Owner: "cr8 dds client expected giống nhau giữa các demo → source nên nằm trong platform;
drone không dùng thì ignore, nhưng arm/hand SẼ dùng." This overrides the
wait-for-2nd-consumer deferral the same way the 2026-06-10 steer created the Phase C
parallel pin: the roadmap (arm/hand) IS the second consumer, design for it now.

Proposed shape (needs codex round — the coupling findings above are all still true):
- Move `cr8_openamp_transport.{cpp,h}` + `cr8_dds_session.{cpp,h}` → platform
  `cr8/dds/` with the PRODUCT-specific seams extracted as a HOOK API (the #4
  weak/strong pattern that already works in this codebase):
  - `dds_hook_ingress_reset()` ← WL `cmd_ingress_reset_jump_seq()` (weak no-op default)
  - `dds_hook_session_first_sample_reset()` ← WL session reset
  - teardown-ordering hook ← HilBridge coupling (HilBridge.cpp:204)
  - endpoint policy (`rpmsg-service-1`/addr `0x0`) + topic/session constants stay
    DECLARATIVE per product (wl_xrce_contract.json already owns the numbers).
- WL = strong-hook consumer #1 (behavior unchanged — parity gates: preprocessed-TU
  diff under exact WL flags, stripped-object parity where hooks are no-ops, fw gate,
  .140 DDS session + restart soak). arm/hand consume later with their own hooks.
- Gate set inherits the Phase-C list + the #4 hook-BINDING nm gate pattern.

## Phase B design rev2 (codex round-1 on the un-defer — ALL findings incorporated)

**Codex verdict round-1: REQUEST-CHANGES — direction OK, hook set insufficient. Rulings adopted:**

1. **Hybrid hook (NOT scattered weak functions):** ONE weak/strong symbol
   `const cr8_dds_product_config *cr8_dds_product_config(void)` returning a
   **VERSIONED struct**: {transport policy, `get_rpmsg_device`, `get_platform`,
   endpoint name/addr/vdev, stream sizes/history, session key/domain/participant,
   entity XML table, topic callback/deserializer, ingress-reset, first-sample-reset,
   metrics callbacks, task stack/priority}. Weak default = disabled/null and the DDS
   build FAILS the gate if the weak wins (nm BINDING gate, #4 pattern).
2. **Session SPLIT, not move (P0):** platform `cr8/dds/` gets the GENERIC XRCE session
   engine; the WL adapter (CmdBody CDR deserialize, CmdIngressRecord/g_dds_q sink,
   WLC1 XML/topic table, Tier-1 metrics, jump first-sample semantics, cmd_ingress)
   stays product-local PERMANENTLY.
3. **OpenAMP provider boundary (P0):** `get_rpmsg_device`/`get_platform` enter the
   config struct; the WL providers stay in WL `src/runtime/rpmsg_demo.c` (vdev owner).
4. **Teardown = EXPLICIT export, not a product callback (P1):** platform exports
   `cr8_dds_transport_on_vdev_teardown()`; the vdev owner (HilBridge) must call
   `SetOpenAmpDevice(nullptr)` → DDS teardown → `platform_release_rpmsg_vdev()` —
   ORDER GATED (static-call/sequence gate on HilBridge.cpp), not abstracted away.
5. **Contract is part of Phase B (P1):** update `wl_xrce_contract.json` — add
   SESSION_KEY, QoS, stream sizes, endpoint addr/name; re-point drift-check paths to
   platform/product-adapter files; **RESOLVE the QoS conflict** (contract says
   RELIABLE/TRANSIENT_LOCAL, docs/wl_chassis_interfaces.md says BEST_EFFORT/VOLATILE)
   by reading the LIVE .140 truth in B0 and fixing whichever is wrong.

**PR decomposition (codex):** B0 (versioned config header + contract/drift updates,
no WL behavior change) → B1 (transport move + provider/reset hooks + WL strong
config; session still WL-local) → B2 (generic session engine to platform; WL adapter
local) → B3 (delete old WL copies, docs/contracts/gates). arm/hand add adapters later.

**Minimum gates (codex, verbatim-adopted):** core neutrality (`cr8/dds/` contains no
/wl, CmdBody, cmd_ingress, g_dds_q, HilBridge, product macros); nm strong-binding
(weak default fails); contract drift checker; clean `Debug/xrce_client*` rebuild +
archive `ar t`/`nm -g` parity; source-list gate (old paths not compiled, platform
paths compiled); preproc-TU normalized diff for pure-move parts + config/nm/static-
call gates for hook-indirected parts; HilBridge teardown-order gate; `.140` live
(cold boot, WLC1, /wl/in/cmd_body nonzero, first-sample-after-reconnect absorbed,
restart soak, poll fallback 0, no errors); negatives (missing strong config, wrong
endpoint, stale contract path, old source inclusion).

## Phase B2 design rev1 (2026-06-12 — NEEDS CODEX ROUND before implement)

B1 MERGED (platform `e9856d6`, WL `3d5f9fc`; codex APPROVE-FOR-B1-MERGE + sequence honored:
platform first, WL re-pinned the merged SHA; post-re-pin gates rerun; `.140` runs the
re-pin-identical fw + the new `deploy_board wl cr8` delegate live-proven).

**B2 = generic XRCE session engine → platform `cr8/dds/cr8_dds_session_engine.{cpp,h}`;
WL adapter stays product-local PERMANENTLY** (rev2 ruling). Split line measured from
WL `cr8_dds_session.cpp` (427 L):

| Platform engine | WL adapter (stays) |
|---|---|
| session/transport statics + `uxr_set_custom_transport_callbacks` registration | `CmdBodyMsg` + `deserialize_cmd_body()` (CDR) |
| `uxr_init/create_session` (key/domain from config) | `wl_on_topic_data()` = old `on_cmd_body_topic` body: deser → `CmdIngressRecord` → first-sample/jump-edge logic → `g_dds_q` (VERBATIM move) |
| reliable streams from product buffers (config) | `cr8_dds_session_reset_first_sample()` + first-sample statics |
| entity creation loop from config entity TABLE + `request_data` (UNLIMITED) per DATAREADER | session XML macros + SESSION_KEY + stream buffers/sizes/HISTORY → into the STRONG CONFIG TU (contract pins re-point there) |
| reconnect outer loop + poll-fallback diag log (engine-owned counters) | gated `CR8_FIRMCAPS_PUBLISHER_ENABLED=0` block (parked; engine entity table already shapes publisher/datawriter kinds for when FirmwareCaps lands) |
| weak `clock_gettime` FreeRTOS-tick stub (weak → any product POSIX wins) | `g_dds_cmd_rx_count` + T1 metrics in the callback |

**Config v2 (version bump 1→2) — three surface changes, the reason this needs a codex round:**
1. `+ uint32_t endpoint_dest_addr` — codex B1 condition (stop conflating local addr with the
   agent's dest in the engine pre-seed; WL truth: both 0x0).
2. `on_topic_data` signature `(uint16_t object_id, const uint8_t *buf, size_t len)` →
   `(uint16_t object_id, struct ucdrBuffer *ub, uint16_t len)` — passing raw bytes would DROP
   the CDR endianness carried by the live `ucdrBuffer`; the adapter deserializes with
   `ucdr_deserialize_*` which honors it. Cost: `struct ucdrBuffer` fwd-decl in the config
   header (type from the vendored eProsima client).
3. entity table entry `+ uint16_t parent_id` and `kind` becomes a platform enum
   (`PARTICIPANT/TOPIC/SUBSCRIBER/DATAREADER/PUBLISHER/DATAWRITER`) — v1's {id,xml,kind} cannot
   express the participant→topic→subscriber→datareader reference chain; engine creates in array
   order, resolves parent by id (DOMAIN_ID applies to PARTICIPANT entries).

**Engine exported names:** keep `cr8_dds_session_init()` + `dds_client_task_fn()` (zero WL
runtime callsite churn; task creation + stack/priority macros stay WL-side in B2).

**Gate set (inherits B1 set + session-specific):** engine neutrality grep; normalized diff
old-session vs engine = only hook/table hunks, adapter callback body byte-comparable; nm
surface deltas exact (adapter syms leave engine TU; `+cr8_dds_product_config` only); fail-on-weak
unchanged + NEGATIVE config-v1-version-mismatch (engine refuses at init — host unit + boot log);
contract pins re-pointed (SESSION_KEY/OUT/IN/HISTORY/CMDBODY_TOPIC_NAME → strong config TU) +
checker PASS; archive parity; `.140` live full B1 set (cold boot WLC1, cmd_body 50-msg stream
0 deser err, 3/3 restart soak + first-sample absorbed, fallback 0, 0 err). Jump-edge semantics:
adapter logic moves VERBATIM (byte-comparable normalized diff) — no live jump-matrix rerun
planned (flag if you require one).

## Phase B2 design rev2 (codex round-1 REQUEST-CHANGES — ALL 4 blockers folded; implement authorized after rev2)

Codex rulings adopted verbatim:
1. **Entity table: `handle` (row identity) TÁCH KHỎI `object_id` (raw XRCE id).** Entry =
   `{handle, parent_handle, object_id, kind, xml, request_data, dc_*}`; engine creates
   `uxr_object_id(object_id, kind)` → WL giữ object_id=1 cho cả 4 kind = RAW XRCE IDs KHÔNG ĐỔI
   (parity); parent resolve bằng `parent_handle` trỏ tới row ĐỨNG TRƯỚC.
2. **`request_data` + delivery control = per-DATAREADER policy trong table** (4 trường uint16
   mirror uxrDeliveryControl; WL = UNLIMITED/UNLIMITED/UNLIMITED/0 như hiện tại) — pin vào contract.
3. **Validation fail-closed** tách thành TU thuần C `cr8/dds/cr8_dds_config_validate.c`
   (host-compilable → negative matrix chạy bằng host cc trong gate
   `tools/check-dds-config-validate.sh`): version!=2, provider/endpoint missing, buffers
   NULL/len 0, history 0, entity_count 0 hoặc > CR8_DDS_MAX_ENTITIES, DATAREADER mà
   on_topic_data NULL, parent_handle không tìm thấy TRƯỚC row (cover parent-after-child),
   duplicate handle. Engine gọi validate ở init; fail → print + task exit (fail-closed).
4. **Jump-edge bench gate trên .140** (không chỉ verbatim-diff): publish jump_sequence
   0→1→1→2 cách ≥1.5 s (vượt rate-limit 1 s của log `[CMD] ... jump=%u seq=%lu` trong
   cmd_ingress.cpp:209) → đọc qua cr8_log_mem, kỳ vọng jump = 0,1,0,1; + reconnect rồi publish
   seq lặp → first-sample absorbed (jump=0).

Rulings giữ: ucdrBuffer* trong seam (fwd-decl only; callback KHÔNG được giữ pointer sau khi
return — ghi trong header); export names giữ nguyên (rename = B3 nếu cần); weak clock_gettime
vào engine TU (+ nm gate: WL = W, product có POSIX clock = strong T thắng); FirmwareCaps parked
WL-side (không vào engine).

Contract additions: section `dds_product_config` {version 2, endpoint_dest_addr, entity_count,
delivery_control}; pins mới: CR8_DDS_PRODUCT_CONFIG_VERSION==2 (platform header),
UXRCE_EPT_DEST_ADDR + WL_DDS_ENTITY_COUNT + DC macros (WL config TU); re-point
SESSION_KEY/OUT/IN/HISTORY/CMDBODY_TOPIC_NAME → WL config TU. Source-list gate: old
`cr8_dds_session.cpp` KHÔNG còn compile (adapter = file MỚI `cr8_dds_wl_adapter.cpp`); WL header
`cr8_dds_session.h` giữ làm shim (re-export engine header + adapter decls + task macros) để
app_main.cpp:324/328 zero-churn.
