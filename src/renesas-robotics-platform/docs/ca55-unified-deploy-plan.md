# Unified CA55 deploy/run for all RZ/V2H products (rev4 + execution record)

> **EXECUTION RECORD (2026-06-12): U1→U3c CLOSED (codex), U4 cleanup = this commit →
> unified CA55 agent deploy DONE for drone + WL.** End state: ONE canonical layout
> (/usr/bin/CustomXRCEAgent + /home/root/agent_libs + rendered unit), one entry
> (`tools/build_app.sh deploy` → platform `deploy_board <product> ca55` with closure
> exact-payload verification), WL cr8/all fail-closed until a stamp-verified WL CR8
> delegate exists. **WAIVER (owner-approved, codex-accepted): the U3c "soak +
> rollback evidence before delete" requirement was REPLACED by a risk-matched gate —
> reference-sweep (board units/scripts + repo docs) + rm-symlink survival across
> restart AND cold boot — because U3c is a layout-only change (the binary/unit were
> already proven on /usr/bin in U3b); wall-clock endurance was already covered by the
> separate R3 9h45 firmware soak.** Rollback anchors stay on the board
> (.preCutover = 9691920e). A reference-sweep gate guards against the legacy path
> being reintroduced (WL tools/check-canonical-agent-path.sh).

> **rev4** (codex round-3 narrow blocker, verified: drone `prepare_board.sh cr8` =
> `deploy_cr8_ssh` + **`seed_drone_data_ssh`** [:912-914] — the seed creates
> `/drone-data/cr8_data/etc/{config.txt,extras.txt}` + `log/` dirs; bare
> `compile.sh deploy-cr8` only copies bins+symlinks → NOT golden-diff-equivalent):
> the drone `deploy.cr8.delegate` is **`prepare_board.sh cr8`** (the full current
> behavior), NOT `compile.sh deploy-cr8`. Delegates are encoded as **structured
> argv arrays / named hook IDs — never arbitrary shell strings** (keeps the
> declarative-only boundary honest). The U1 dry-run/golden gate for drone cr8/all
> MUST include the drone-data seed actions (`etc/config.txt`, `etc/extras.txt`,
> `log/`) alongside the stamp-gated firmware copy.

> **rev3** (codex round-2 narrow blocker, verified: WL `compile.sh` exposes only
> build/rebuild/clean/build-tools/help — NO deploy-cr8, NO BUILD_TYPE_STAMP):
> `deploy.cr8` is DECLARATIVE AND OPTIONAL per product. Drone: `cr8.delegate` →
> its existing stamp-verified path. WL in U1: cr8 ABSENT/unsupported until a WL
> stamp-verified deploy path exists; `deploy_board.sh cr8|all` FAILS CLOSED with
> "no stamp-verified CR8 delegate" when the product has none — NEVER a generic
> platform-side copy of `asxxx_wheel_robot_*.bin`. U1 dry-run/golden gates assert
> exactly this (drone shows a delegate; WL cr8/all excludes-or-fails clearly).
> `pack` prints "not implemented in U1" + exits non-zero. Agent closure manifest:
> deploy VERIFIES the checksum manifest BEFORE any board mutation (emit-at-build
> alone is not a gate).

> **rev2** incorporates codex round-1 REQUEST-CHANGES (all 6 findings verified true on
> the real repos): WL path migration gets a compatibility BRIDGE (no one-step
> migrate+delete); platform owns DECLARATIVE deploy metadata only (partition/SD/flash/
> board-prep stay product-local — consistent with tools/build.sh:176 "deploy stays in
> the product wrapper"); Poky staging is REQUIRED (SDKTARGETSYSROOT lib closure) —
> solved via a build-time stamped closure artifact; --pack is OUT of U1 scope (its
> generated install.sh currently uses ON-BOARD rsync — must be golden-diffed/replaced
> in its own phase); CR8 sub-mode DELEGATES to the product stamp-verified path;
> arm/hand wording corrected. Minimum U1 gate set adopted verbatim (§5).

> Owner steer (2026-06-11): "unify lại cách deploy/run phù hợp nhất cho tất cả các demo
> hiện nay là drone/wl và tương lai là arm/hand. User sẽ chỉ cần dùng/chạy 1 auto script
> chung để deploy xuống ca55/linux sdcard." Trigger thực tế: the owner hit the
> `libfastdds.so.3.6.1.0` bare-run error on .140 — symptom of per-product drift.

## 1. Current state (the drift this kills)

| aspect | drone (.141) | WL (.140) |
|---|---|---|
| agent binary | `/usr/bin/CustomXRCEAgent` | `/home/root/CustomXRCEAgent` |
| runtime libs | `/home/root/agent_libs` (unit drop-in sets env) | `/home/root/agent_libs` (unit Environment=) |
| systemd unit | `custom_xrce_agent.service` + `fastdds-version.conf` drop-in | `custom_xrce_agent.service` (inline env) |
| deploy script | `prepare_board.sh` (partition/check/cr8/ca55/ros2/all/--pack, stamp-gated) + `compile.sh deploy-cr8` | `board/ca55/deploy_ca55.sh` |
| CR8 bins | `/boot/cr8_data/rzv2h_px4_freertos_*.bin` (+legacy symlinks) | `/boot/cr8_data/asxxx_wheel_robot_*.bin` |
| extras | ros2 ws, DRP-AI models, SD p3 etc/ | gazebo/sim assets host-side only |

Both products already consume the SAME platform agent source + `products/*.yaml`
manifests + `app/common/systemd` templates (`tools/render_systemd.py`) — the deploy
layer is the last per-product fork.

## 2. Target

ONE canonical, product-parameterized deployer in the platform:

```
tools/deploy_board.sh <product> [--host <ip>] [cr8|ca55|all|pack]
```

- Reads `products/<product>.yaml` — NEW `deploy:` section, **STRICTLY DECLARATIVE
  (codex round-1 boundary): file manifests, destinations, modes/owners, rendered
  units, service names, checksums. NO shell snippets except named hooks. Platform
  owns the metadata + the generic executor; partitioning, SD-card mutation,
  flash/CR8-boot coupling and product board-prep STAY product-local wrappers**
  (consistent with the existing layer contract: `tools/build.sh:176` "deploy stays in
  the product wrapper", `build_agent_core.sh:14-15`).
- **Unified runtime layout (canonical = drone-style, reached via BRIDGE):** binary in
  `/usr/bin`, FastDDS 3.6 libs in `/home/root/agent_libs`, unit rendered from the
  platform template. WL migration is **multi-step, never migrate+delete in one PR**
  (codex blocker 1; today `products/wl.yaml:43-44` still renders `/home/root` paths):
  dual-install (or symlink) `/home/root/CustomXRCEAgent` ↔ `/usr/bin/CustomXRCEAgent`
  during transition → switch systemd ONLY after the .140 live gate → old path deleted
  only in a LATER retire PR with soak/rollback evidence.
- **Poky staging stays (codex blocker 3):** `_stage_libs` needs `SDKTARGETSYSROOT`
  (libssl/libcrypto 1.1 + FastDDS/FastCDR closure — drone deploy_ca55.sh:41-72, WL
  :36-66). Resolution: a **build-time stamped agent-closure artifact** (staged dir +
  checksum manifest, produced where Poky is already sourced); `deploy_board.sh`
  consumes the pre-staged closure and is then genuinely ssh/scp-only. No naive
  "drop Poky".
- Hardened patterns reused: tar+scp transport, atomic `.new → mv`, BUILD_TYPE_STAMP
  verification via DELEGATION (below), `.pre*` backups, fail-closed missing sources.
  **Caveat recorded (codex finding 4): the drone `--pack` flow's generated install.sh
  currently runs ON-BOARD `rsync` (prepare_board.sh:833-849) — pack is OUT of U1
  scope; its own later phase must golden-diff and replace rsync (boards are not
  guaranteed to have it).**
- **CR8 sub-mode = DELEGATE-ONLY, DECLARATIVE + OPTIONAL (codex blockers 5 + round-2):**
  `deploy.cr8.delegate` in the product yaml names the product's stamp-verified
  command; the platform NEVER reimplements firmware provenance, partitioning or
  flash. **Drone declares its delegate = `prepare_board.sh cr8` — the FULL current
  behavior: stamp-gated firmware copy (`deploy_cr8_ssh`, which internally runs
  `verify_build_type_stamp_cr8`) AND the drone-data seed (`seed_drone_data_ssh`:
  `etc/config.txt`, `etc/extras.txt`, `log/` — codex round-3: a bare
  `compile.sh deploy-cr8` would silently DROP the seed = behavior regression). WL
  declares NONE in U1 (verified: WL compile.sh has no deploy-cr8 and no
  BUILD_TYPE_STAMP) — `deploy_board.sh cr8|all` for WL fails closed with a clear
  "no stamp-verified CR8 delegate" error.** A WL CR8 delegate is its own future PR
  (port the stamp gate to WL compile.sh first). Delegates in the yaml are
  **structured argv arrays / named hook IDs, never free-form shell strings.**
- arm/hand onboarding (corrected wording): **mostly-declarative CA55 payload once the
  product wrapper exists** — a new product still needs its wrapper/target identity,
  CR8 artifact naming (or "none"), service policy, and its board-safety gates.

## 3. PR decomposition (each gated, lockstep; reshaped per codex round-1)

- **PR-U1 (platform, additive, NO product behavior change):** `tools/deploy_board.sh`
  (declarative executor + dry-run) + `deploy:` schema + `check-product-yaml.py`
  extension + build-time agent-closure staging/stamp. Pack EXCLUDED. Gate set = §5.
- **PR-U2 (drone consumes):** ca55 wrapper delegates; `.141` gate (agent restart +
  /fmu + RPC baseline; CR8 leg unchanged — still the product stamp path).
- **PR-U3a (WL consumes, BRIDGE only):** WL uses the canonical deployer with
  dual-install/symlink (`/home/root` kept working); unit NOT yet switched; `.140`
  gate (service start via old path, WLC1 session, /wl, restart ×3).
- **PR-U3b (WL unit switch):** systemd ExecStart → `/usr/bin` after U3a gate;
  `.140` live gate + rollback evidence; old binary STAYS as symlink.
- **PR-U3c (retire, later):** delete `/home/root` legacy path only after soak +
  rollback evidence; `products/wl.yaml` rendered paths updated in the SAME PR as the
  unit switch (U3b) so yaml/unit/board never diverge.
- **PR-U4 (retire dupes + docs):** delete superseded per-product ca55-deploy code;
  README "Run on board" sections point at the ONE flow.

## 4. Codex round-1 rulings (resolved)

1. Platform owns DECLARATIVE metadata + generic executor only; destructive/board-prep
   orchestration stays product-local (blocker 2 — accepted).
2. CR8 leg: delegate-only (blocker 5 — accepted; matches our lean).
3. Poky: keep for STAGING via build-time stamped closure artifact; deploy consumes it
   (blocker 3 — accepted; "drop Poky" retracted).
4. WL path migration: bridge phases U3a/U3b/U3c (blocker 1 — accepted).
5. Pack: out of U1; later phase must remove ON-BOARD rsync from generated install.sh
   (finding 4 — accepted).
6. Agent-leg deploy gate: the §5 closure gate (aarch64 + RPATH hygiene + 5-lib
   closure + symlink chain + checksum manifest) IS the deploy-time agent stamp.

## 5. Minimum U1 gate set (adopted verbatim from codex round-1)

- Schema positive/negative tests — `deploy:` is declarative data only; no hidden
  shell except named hooks.
- Dry-run emits exact file source, destination, mode, owner, service actions, and
  backup/rollback plan for BOTH drone and WL.
- Golden-diff of dry-run vs today's drone/WL deploy actions, incl. drop-ins/env/
  wrapper differences.
- systemd render for both products; fail on unfilled placeholders; semantic compare
  vs the checked-in units.
- Agent closure gate: binary exists, aarch64, no RPATH/RUNPATH leak, required five
  libs present, symlink chain preserved, no duplicate basenames, checksum manifest
  emitted at build AND **VERIFIED by deploy BEFORE any board mutation** (codex
  round-2 tightening).
- CR8 gate: delegates to the product-local stamp-verified path only; products with
  NO declared delegate (WL in U1) fail closed on cr8/all with a clear message —
  asserted in the dry-run/golden gates for BOTH products; **the drone cr8/all
  golden-diff MUST show the drone-data seed actions
  (`/drone-data/cr8_data/etc/{config.txt,extras.txt}`, `log/`) in addition to the
  stamp-gated bin copy** (codex round-3); delegates encoded as structured argv /
  named hook IDs only; NO partition/SD-card mutation in platform U1.
- `pack` CLI: prints "not implemented in U1", exits non-zero.
- WL compatibility gate: NO removal of `/home/root/CustomXRCEAgent` until bridge +
  `.140` live gate + rollback + soak evidence exist.
