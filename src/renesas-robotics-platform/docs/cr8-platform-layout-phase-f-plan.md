# Layout Phase F — physical re-home to the target tree (rev2, 2026-06-10)

> rev2: codex round-1 REQUEST-CHANGES incorporated (direction not blocked). Changes:
> F2 re-scoped from "agent build-glue" to the full `app/` consumer surface (products YAML,
> ROS builds, systemd render, model locks, SHM drift checks); F2 board gate now MANDATORY
> (staged deploy + agent restart-confirm per board); `bridge/agent/contracts/` promoted to
> `shared/contracts/` inside F2 (cross-core contract was about to land under ca55/ by
> accident); F2 gets its own fail-closed rg sweep; F1/F2 split confirmed (never combined);
> segger_rtt stays `third_party/`, `targets/` stays root (both ruled).

Phases A–E made the platform the single source for all shared CR8/CA55 infra, but the
DIRECTORY SHAPE still carries the legacy `bridge/` mixing (the original problem named in
`docs/cr8-platform-source-layout-plan.md`). The add-only rule deferred renames "until the
consumers are unified" — that precondition is now MET (per-product copies are gone, every
consumer goes through CMake paths in exactly 2 product repos + platform-internal refs, and
the gate suite pins ABI/wiring independent of paths). Phase F is the deliberate, final
re-home. Pure-path: ZERO semantic change allowed.

## 1. Gap analysis — target vs current (measured 2026-06-10)

| Target | Current | Action |
|---|---|---|
| `ca55/agent/` | `bridge/agent/` | **F2** git mv |
| `ca55/app/` | `app/` (common+products) | **F2** git mv |
| `ca55/systemd/` | `app/common/systemd/custom_xrce_agent.service.in` exists and MOVES WITH `ca55/app` in F2; `ca55/systemd/` itself is only for FUTURE board-level shared units outside the app catalog (codex r2 wording fix) | **F3** add-only |
| `cr8/runtime/` | `bridge/runtime/` | **F1** git mv |
| `cr8/openamp/` | `bridge/openamp/` | **F1** git mv |
| `cr8/freertos-port/` | `freertos-port/` (root) | **F1** git mv |
| `cr8/rpc/` | — (CR8 RPC client still drone-local; D3/D4 deferred) | created when D3/D4 land |
| `cr8/debug/` | `cr8/debug/rzv2h_cr8_debug.h` ✓ | done (Phase A) |
| `cr8/dds/` | `cr8/dds/micro_xrce_client.cmake` ✓ | done (Phase C) |
| `shared/rpc/` | ✓ (Phase D1) | done |
| `shared/contracts/` | **`bridge/agent/contracts/wl_xrce_contract.json`** (platform ALREADY owns it — rev1 misclassified it as WL-repo-resident) | **F2** promote to `shared/contracts/` (it is a CR8<->CA55 cross-core contract; a blind `bridge/agent` move would bury it under `ca55/`) |
| `shared/targets/` | `targets/` at root (rzv2h_ca55_cr8.yaml + example) | **F3** (or keep root — see §4 Q3) |
| `third_party/Micro-XRCE-DDS-{Agent,Client}` | ✓ | done |
| (`cr8/debug/segger_rtt` in the user sketch) | `third_party/segger_rtt` | **KEEP third_party** — see §4 Q2 |

Also at root (untouched by F, named for completeness): `products/` (drone.yaml, wl.yaml),
`manifests/` (*.repos), `models/`, `tools/`, `docs/`.

Reference inventory to rewrite (measured): product CMakeLists refs to
`rzv2h-platform/{bridge,freertos-port}` — drone 16 lines, WL 13 lines; platform-internal —
`bridge/agent/CMakeLists.txt` (`../openamp`, `../runtime`), `tools/check-rsctbl-abi.py` +
`tools/check-openamp-memmap.py` (DEFAULT/PLATFORM_COPIES paths), `tools/freertos-diff.sh`,
`tools/build.sh` (agent dir), product `tools/build_app.sh` wrappers + deploy scripts
(`board/ca55/deploy_ca55.sh` paths into the submodule), CI gate invocations, docs.

## 2. Why now (and why it is cheap now)

- 2 products only; the arm/hand bootstrap will multiply consumers — every later rename costs
  one more lockstep repo.
- The Phase-E gate suite makes path moves near-zero-risk: per-TU stripped-object parity must
  be BYTE-IDENTICAL for a pure move (Phase A/B/E precedent), `check-openamp-memmap.py` +
  `check-rsctbl-abi.py` pin the ABI regardless of location, compile-DB `-M` gate proves
  resolution, and the known gotchas are recorded (stale ninja objects, compdb -x, fw md5
  shifts from link order → board reboot-confirm).
- `git mv` preserves history; no content edits beyond `#include`-relative and path literals.

## 3. Decomposition

### F1 — CR8 re-home (platform + 2 lockstep product PRs, both boards)
1. Platform: `git mv bridge/openamp cr8/openamp`, `git mv bridge/runtime cr8/runtime`,
   `git mv freertos-port cr8/freertos-port`; fix platform-internal refs (agent CMakeLists
   `../openamp` → `../../cr8/openamp` etc., gate-tool default paths, freertos-port.cmake
   self-refs if any, docs links). `bridge/` keeps ONLY `agent/` after F1.
2. Drone PR: rewrite the 16 path refs + re-pin; WL PR: 13 refs + re-pin.
3. Gates per product: stripped-object parity vs pre-F1 build — **100% byte-identical
   expected** (pure path move; compare against build.ninja paths, not find — gotcha (h));
   compile-DB `-M` gate re-run (pinned headers now under `cr8/`); memmap+abi gates PASS;
   rg sweep for `bridge/openamp|bridge/runtime|rzv2h-platform/freertos-port` = zero
   (allowlist: docs/history); fw rebuild → md5 will change (obj paths shift link layout —
   Phase B precedent) → **board reboot-confirm both** (.141 boot+RPC+fmu, .140 session+/wl)
   + 1 agent-restart each. No soak needed (no semantic change claimed or possible if parity
   holds).

### F2 — CA55 re-home (rev2: full `app/` consumer surface, mandatory board gate)
`git mv app ca55/app` is NOT just agent build-glue (codex finding 1): `products/drone.yaml`
+ `products/wl.yaml` reference `app/common/ros`, `app/products/*/ros`,
`app/common/systemd/*.service.in`, sim roots; `tools/render_systemd.py`,
`tools/check-ros-product-deps.py` and `preset-drone.cmake` (rzv2h_shm, drpai_runtime subdir)
resolve `app/` paths.
1. Platform: `git mv bridge/agent ca55/agent`, `git mv app ca55/app`,
   **`git mv bridge/agent/contracts shared/contracts`** (cross-core contract promotion —
   codex finding 3) — then delete the empty `bridge/`; rewrite: `tools/build.sh`,
   preset/plugin internal paths, `tools/render_systemd.py` + `check-ros-product-deps.py`,
   `products/*.yaml` path entries, model-lock manifests if they embed `app/` paths,
   SHM-drift checker path (`check-pose-shm-drift.sh` target), gate default paths
   (agent-core `rsc_table.h` in check-rsctbl-abi/memmap), CI invocations, docs.
2. Products: `tools/build_app.sh` + `board/ca55/deploy_ca55.sh` + any CI path updates
   (no CR8 firmware change in F2). **Including the optional WL Gazebo plugin ref
   `wheel_legged_robot/CMakeLists.txt:607` (`src/rzv2h-platform/app/products/wl/sim/
   gazebo_plugin`) — rewrite + add a BUILD_GAZEBO_PLUGIN=ON configure-only gate (codex r2
   P2).** WL_APP_ROOT is product-local (unaffected); WL_SIM_DRIVERS_ROOT is covered by the
   products/wl.yaml rewrite.
3. Gates (rev2-hardened):
   - agent rebuilds both products (drone needs `RZV_DRP_TVM_DIR`); `nm -D` defined+undefined
     IDENTICAL; all in-build agent gates green;
   - **product ROS builds (or the CI-equivalent `check-ros-product-deps` run) against the
     rewritten `products/*.yaml`; systemd render (`render_systemd.py`) output byte-compared
     pre/post; model-lock validation; SHM drift check runs green at its new path** (codex
     finding 1);
   - **fail-closed rg sweep** for `bridge/agent`, `rzv2h-platform/bridge/agent`, root
     `app/` (word-boundary; allowlist `ca55/app`), stale `ros/` CI paths, and
     `wl_xrce_contract` old-path references (codex finding 4);
   - **MANDATORY board gate** (codex finding 2): staged agent deploy + 1 real agent
     restart-confirm per board, including `/proc/<pid>/maps` canonical-library verification
     (proves the rewritten build/deploy/staging chain end-to-end — nm identity alone proves
     none of it).

### F3 — add-only homes (no board risk, lands with content)
`ca55/systemd/` (future board-level shared units outside `ca55/app/common/systemd`) and
FUTURE ADDITIONAL contracts under `shared/contracts/` (wl_xrce_contract.json itself moves in
F2 — codex r2 wording fix). No deadline; each lands with its first real content.

## 4. Codex round-1 resolutions (was: open questions)
Verdict: REQUEST-CHANGES on the plan, direction NOT blocked. All findings incorporated:
1. **F2 re-scoped** (finding 1, P1): `app/` consumer surface (products YAML, ROS deps gate,
   systemd render, model locks, SHM drift) is now first-class in the F2 inventory + gates.
2. **F2 board gate mandatory** (finding 2, P1): staged deploy + agent restart-confirm per
   board + `/proc/maps` canonical-lib verification. "nm identity = enough" withdrawn.
3. **Contracts promotion** (finding 3, P1): `bridge/agent/contracts/` (platform-owned
   `wl_xrce_contract.json` — rev1 misclassified it) moves to `shared/contracts/` IN F2,
   never under `ca55/`.
4. **F2 fail-closed rg sweep** (finding 4, P1): bridge/agent + root app/ + stale ros/ CI
   paths + contract old-paths, with reviewed allowlist.
5. **F1/F2 stay split** (finding 5): CR8-firmware-path move and CA55/app/build/deploy move
   are never combined — failure attribution.
6. **segger_rtt stays `third_party/`** (finding 6): vendored upstream code; `cr8/debug/`
   keeps first-party wrappers only. Target sketch amended.
7. **`targets/` stays root** (finding 7): build metadata next to `products/`+`manifests/`;
   `shared/` reserved for cross-core contracts/API surfaces. Target sketch amended.
Execution-order ruling: rpmsg-logger M0 is independent (run anytime); land Phase F first;
logger option B (semantic agent change) only afterwards as its own gated workstream.

## PHASE F2 EXECUTED (2026-06-10) — evidence record

Platform code SHA `bb33f86` (this doc commit is ahead; products pin the gated code SHA).
Moves: `bridge/agent` → `ca55/agent`, `app` → `ca55/app`, `bridge/agent/contracts` →
`shared/contracts` (promotion, same commit); `bridge/` removed. Measured consumer surface
beyond the plan's inventory: product CMakeLists carry `-I src/rzv2h-platform/bridge/agent/core`
in the **CR8 firmware build** (drone :440/:559, WL :435/:478 — B2-B4 heritage) → rewritten;
covered by an added CR8-firmware parity gate.

Gate results (all PASS):
- (a) agent rebuild both products (drone with RZV_DRP_TVM_DIR override): `nm -D`
  defined+undefined **IDENTICAL** to pre-F2 binaries; in-build gates green
  (rpc-split PASS(drone strong)/PASS(wl weak), flag-leak, quarantine, rpath, SONAME).
- (b) check-ros-product-deps OK against rewritten YAMLs; check-product-yaml schema OK
  (after fixing the gate: `rsc_table_headers` may be empty — `67a9e40` had left wl.yaml
  failing schema on main); colcon-base-paths 22 pkgs OK.
- (c) systemd render byte-identical pre/post (drone + wl).
- (d) model-lock validate OK (2 locks). (e) SHM drift PASS at new path.
- (CR8 parity) firmware rebuild both products: **md5 UNCHANGED**
  (drone eb5e10ac/58fd0bc0, WL dca3fecd/f958a8a7 with ENABLE_HIL=ON CR8_CMD_SOURCE=DDS)
  → zero firmware change, no board CR8 cycle needed (F1 ruling).
- (f) fail-closed rg sweep 0 hits across platform+drone+WL non-docs (incl. platform-side
  products/+tools/+manifests — gotcha k); WL Gazebo `BUILD_GAZEBO_PLUGIN=ON` configure
  gate: rewritten `ca55/app/products/wl/sim/gazebo_plugin` path RESOLVES (CMake parses the
  plugin's CMakeLists; the find_package(gz-sim8) failure is a pre-existing host-env gap,
  location-independent).
- (g) board gates: `.141` staged deploy (atomic) + restart-confirm — RPC endpoint ready,
  UXRCE ready, AI active, `/fmu`=51, vehicle_status 1.765 Hz, agent pid maps load canonical
  `/home/root/agent_libs/{libfastcdr.so.2.2.7, libfastdds.so.3.6.1.0,
  libmicroxrcedds_agent.so.3.0.1}`, 0 real errors. `.140` staged deploy + restart-confirm —
  WLC1 session re-established + participant/topic/subscriber/datareader, `/wl`=1, 0
  errors/barrier_timeout, canonical libs verified in /proc/maps.

F1 leftovers fixed in F2 (sweep catches): platform-alone.yml `bridge/{openamp,runtime}`
dir check (job was failing on main), stale `ros/` CI scan steps (root `ros/` no longer
exists), CODEOWNERS `/bridge/` + `/freertos-port/`, `rzv2h_platform_config.h` -I hints,
`freertos-diff.sh` message, agent-side `bridge/openamp` comments, and the wl.yaml schema
gate break from `67a9e40`.

Remaining Phase F: **F3 add-only** (ca55/systemd board-level units, future contracts) —
lands with first real content, no deadline.
