# Pack/deploy rsync removal — design rev1 (2026-06-12)

**Trigger:** U-series finding (ca55-unified-deploy plan): `--pack`'s generated `install.sh`
runs `rsync` ON-BOARD. **Measured 2026-06-12: BOTH boards (.141 drone, .140 WL) have NO rsync**
(stock Yocto) — so two of the three rsync classes in drone `prepare_board.sh` are broken
against a stock board, not just unclean.

## Inventory (drone `prepare_board.sh`)

| Class | Sites | Runs where | Status | Fix |
|---|---|---|---|---|
| **A — host→board over ssh** (`rsync_dir()` :194 + 3 callers :580/:588/:595 — DRP-AI libs, pose model, yolov8n) | host, but rsync-over-ssh REQUIRES rsync on the BOARD side | **BROKEN on stock board** (likely never exercised from this host — DRP-AI SDK absent) | rewrite `rsync_dir()` body to the repo-canonical tar pattern: `ssh mkdir -p dest && tar -C src -czf - . \| ssh tar -xzf - -C dest` (semantics match `rsync -az src/ dest/` = merge contents). Call sites unchanged. |
| **B — host→local staging** (:608/:616/:623/:627 SD-mount root; :829-:834 pack_dir) | host only | works (host has rsync) but breaks in rsync-less CI containers | swap to `mkdir -p dst && cp -a "src/." "dst/"` — trivial, env-independent |
| **C — ON-BOARD `install.sh`** (generated heredoc; `rsync -a "$d/" "/$d/"` for boot/home/usr/etc + drone-data) | **on the board** | **BROKEN on stock board** (the original U1 finding) | `cp -a "$d/." "/$d/"` + **stop services FIRST** (see hazard) |

## Hazard called out for review: ETXTBSY

`rsync` writes tmp+rename, so it could overwrite a RUNNING binary (e.g.
`/usr/bin/CustomXRCEAgent`). `cp -a`/`tar -x` write in place → `ETXTBSY` on a running
executable. The generated `install.sh` today syncs FIRST and only touches services at the end —
that ordering only ever worked because of rsync's rename trick. Fix folded into Class C:
`install.sh` must `systemctl stop custom_xrce_agent` (+ optional services, `|| true`) BEFORE the
copy and `enable --now` after `daemon-reload` — same stop-swap-restart shape as the hardened
`board/ca55/deploy_ros.sh` (which already replaced the old Class-A ROS rsync path and is the
precedent: tar+scp, services stopped during swap).

## Gates (when implemented)

- `bash -n` + generated-`install.sh` grep gate: **0 `rsync` references in anything that executes
  ON the board** (install.sh heredoc + every `rssh`'d snippet); repo-wide sweep that
  prepare_board.sh's remaining `rsync` hits are Class-B host-local only (or zero if B swapped).
- Pack staging build host-side: `--pack` produces the tree + new install.sh; goldens for the
  install.sh body.
- Board gate (.141): generate pack → scp → run `install.sh` live (content == current board state
  ⇒ low-risk) → services healthy, `/fmu=51`, agent restart OK; NEGATIVE: install.sh on a path
  with a running agent must NOT die on ETXTBSY (stop-first proves it).
- Class A live gate only when DRP-AI artifacts exist on a host (deploy_ros2_ssh path) — else
  bench-test `rsync_dir()` replacement against a scratch dir on .141.

## Status

Design only (this doc). Implementation = drone-repo PR (prepare_board.sh + generated
install.sh), board-gated on .141. No platform code change (this doc is the cross-repo record).
