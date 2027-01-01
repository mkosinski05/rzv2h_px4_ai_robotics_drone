# Firmware follow-up A — rename `src/platform` → `src/soc_platform` (plan for codex review)

## Why
Both product repos have a CR8 firmware dir `src/platform` (the **SoC platform**: rsc_table, OpenAMP
config, platform_info, MPU/SDRAM layout) that collides by name with the `src/rzv2h-platform` submodule
(the shared CA55 catalog). The collision is a real source of confusion. Codex (review #2) approved the
rename, ordered it AFTER the #1 CA55 P0/P1 fixes (now done) and BEFORE #4/#5, one product at a time,
board-gated. Proposed name: **`src/soc_platform`** (not another "platform" variant).

## Actual blast radius (measured, NOT the "~153" firmware-tree-normalization myth)
`src/platform` itself is referenced by ~10 functional spots. The e²studio `.cproject` lists objects by
**basename** (`src/platform_info.o`, `src/rsc_table.o`) — **dir-rename-insensitive**, so the rename does
NOT touch e²studio config (it also drives the build via CMake, the source of truth). No `src/platform`
source-FOLDER entry exists in `.cproject`/`.project`.

### Drone (`rzv2h_drone_px4-private`)
- `git mv src/platform src/soc_platform` (8 files: OpenAMP_RPMsg_cfg.h, pd_axi_on.{c,h}, platform_info.{c,h}, rsc_table.{c,h}, rzv_sdram_layout.h).
- `CMakeLists.txt`: 6 refs — include dir (lines 253, 453, 539) + sources (296 pd_axi_on.c, 297 platform_info.c, 300 rsc_table.c) → `src/soc_platform`.
- `src/rpc/remote_storage_rpc.c:14`: `#include "platform/rzv_sdram_layout.h"` → `#include "soc_platform/rzv_sdram_layout.h"` (CMake adds BOTH `${SRC}/src` and `${SRC}/src/platform` as include dirs, so the `platform/` prefix resolves via `src/`; the subdir name changes).
- `board/ca55/agent/rsc_table.h:64`: comment only.
- `.cproject`: NO change (object basenames unaffected).

### WL (`wheel_legged_robot`)
- `git mv src/platform src/soc_platform` (7 files; no rzv_sdram_layout.h).
- `CMakeLists.txt`: 4 refs — sources (274-276) + include dir (460) → `src/soc_platform`.
- `board/ca55/agent/README.md:36`: comment only. (memory/SESSION_BACKUP refs are historical — leave.)

### Platform (`rzv2h-platform`) — must move IN LOCKSTEP with each product's pin bump
- `products/drone.yaml:78` + `products/wl.yaml:63`: `rsc_table_headers: ${PRODUCT_ROOT}/src/platform/rsc_table.h` → `…/src/soc_platform/rsc_table.h` (the agent rsc_table ABI guard reads this).
- `bridge/agent/contracts/wl_xrce_contract.json:43,53,54`: `…/src/platform/rsc_table.h` → `…/src/soc_platform/rsc_table.h`.
- `tools/check-rsctbl-abi.py:20`: usage comment.

## Migration sequence (one product at a time, board-gated)
The platform `rsc_table_headers`/contract path must match the product's checkout, so each product flips
WITH a coordinated platform change + pin bump:
1. **Platform PR**: update the rsc_table_headers + wl_xrce_contract.json paths to `src/soc_platform`,
   merge, note the new pin. (Both products' yaml flip together — but each product only consumes its own.)
   ⚠️ This is the lockstep risk: between the platform flip and a product's `git mv`, that product's
   `--mode resolved` + agent ABI guard would look for `src/soc_platform/rsc_table.h`. Mitigation: do the
   product `git mv` + pin bump in the SAME change window per product (drone first, then WL), or have the
   guard accept either path during the transition.
2. **Drone**: `git mv` + CMakeLists + the one `#include` + comment; bump pin; **board-gate .141**:
   `./compile.sh build` (CR8 firmware links), deploy-cr8, CR8 boots, `/dev/rpmsg*` present, agent
   reconnects (XRCE `/fmu` topics), RPMsg loopback. Then push.
3. **WL**: same `git mv` + CMakeLists + comment; bump pin; **board-gate .140** (CR8 boot, RPMsg, agent).
4. Rollback per product = revert the `git mv` commit + pin (reversible; no msg-ABI/DDS impact — this is a
   pure firmware-tree rename, no type hashes change).

## Open questions for codex (the one-way-door / sequencing checks)
1. **Lockstep ordering**: platform `rsc_table_headers`/contract path vs the per-product `git mv`. Flip
   platform + drone together first (WL yaml temporarily points at a path WL hasn't moved yet — but WL
   isn't built in that window)? Or make `check-rsctbl-abi.py` accept `src/(platform|soc_platform)` during
   the transition? Which is safer?
2. **e²studio**: confirm the `.cproject` object-basename entries (`src/platform_info.o`) are inert under a
   DIR rename (no source-folder/linked-resource entry to update), and that `memory_regions.ld`
   regeneration isn't path-sensitive to `src/platform`.
3. **Include style**: is changing `#include "platform/rzv_sdram_layout.h"` → `"soc_platform/…"` correct
   given both `src/` and `src/platform` are `-I` dirs, or should the include become `"rzv_sdram_layout.h"`
   (relying on the `src/soc_platform` -I dir) to be rename-proof in future?
4. Any other consumer of `src/platform` paths I missed (CI, deploy scripts, .gitignore, docs that are
   load-bearing vs historical)?
5. Confirm this is NOT a one-way door (pure tree rename, fully revertible, no DDS/ABI hash change) — so a
   board gate per product is sufficient, no compat shim needed.
