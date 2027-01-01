# #4 follow-up — two latent drone-only guard bugs (found on first drone build)

**Status:** applied on `feat/4` (fast-tracked, host-validated); full codex round pending.
**Branch:** `feat/4-agent-core-plugin-split` (platform)
**Scope:** two guard-script fixes only — `tools/check-agent-rpc-split.sh` (+6/-1) and
`tools/check-product-flag-leak.py` (+8/-2). **No change to any binary, link, CMake target,
or the #4 split itself.**
**Companion:** [agent-core-plugin-split-plan.md](agent-core-plugin-split-plan.md)

## TL;DR

The #4 drone agent was built for the first time on this host (DRP-AI TVM SDK is now
present locally — earlier sessions lacked it). The build succeeded and the **link is
correct**: the drone `CustomXRCEAgent` binary genuinely contains
`px4_openamp_rpc_server_init_async()` and the `px4_param_converter` symbols — the
strong drone hook beat the weak core no-op exactly as #4 intended.

Two POST_BUILD guards then failed — **both spurious, both #4 left latent because the drone
agent had never been built (no DRP-AI), so these drone-only guard paths had never run.**
WL never tripped either (its agent built fine, but the WL paths dodge both bugs). After the
two fixes the drone build is **fully green** (`PASS(drone)` split-gate, `PASS` flag-leak,
rpath/SONAME/quarantine all OK).

1. **nm split-gate** (`check-agent-rpc-split.sh`) — `pipefail`+`grep -q` SIGPIPE false
   "absent". (§1)
2. **product-flag-leak guard** (`check-product-flag-leak.py`) — stale hard-coded core-TU
   list still names the two files #4 moved to the plugin. (§2)

---

## §1 — nm split-gate `pipefail`/SIGPIPE false-failure

The POST_BUILD nm-gate **falsely reported the PX4 symbols ABSENT** and failed the build.
Root cause is a `pipefail` + `grep -q` SIGPIPE race in the gate's `have()` helper, *not* a
linker problem. The gate had only ever run on WL before (no DRP-AI ⇒ no drone agent
build), and the WL checks happen to dodge the bug. First contact with the drone path
exposed it.

## Evidence the binary is correct (so this is a test bug, not a code bug)

- `/usr/bin/nm -C CustomXRCEAgent` →
  `0000000000058330 T px4_openamp_rpc_server_init_async()` plus all
  `T px4_param_converter::{should_convert_params,text_to_bson,bson_to_text}`.
- Link map (`-Wl,-Map`) shows the pull chain that #4 relies on:
  `custom_agent.cpp.o` → pulls `agent_plugin_drone.cpp.o` (strong `agent_plugin_rpc_init`)
  → pulls `px4_openamp_rpc_server.cpp.o` (its `px4_openamp_rpc_server_init_async` ref)
  → pulls `param_converter.cpp.o` (its `should_convert_params` ref).
  `agent_plugin_noop.c.o` is pulled only for `agent_plugin_transport_policy` — a hook the
  drone plugin legitimately does not override.
- In-gate debug probe printed `syms_lines=3623  direct_hit=1` (symbol present in the
  captured symbol table) on the same run where `have()` returned "absent".

## Root cause

```sh
set -euo pipefail
syms="$($NM -C "$BIN" 2>/dev/null || true)"
have() { printf '%s\n' "$syms" | grep -q -- "$1"; }   # <-- the bug
```

`grep -q` exits **0 the instant it finds a match** and closes the pipe. `printf`, still
writing the remaining lines of a **3623-line** symbol table, then gets **SIGPIPE → exit
141**. Under `set -o pipefail` the pipeline's status is the rightmost non-zero — **141** —
so `have()` returns non-zero and the caller concludes the symbol is *absent*.

Deterministic reproduction (flat `bash -c`, matching cmake's `bash check-...sh`):

| `have()` form (pipefail on, 3623-line `syms`, symbol present) | rc, 8/8 runs |
|---|---|
| `printf '%s\n' "$syms" \| grep -q -- "$1"` (current) | **141** (false "absent") |
| `grep -q -- "$1" <<<"$syms"` (proposed) | **0** (correct) |

It is a race (an interactive shell sometimes wins it and prints "found"), but in the
batch context the gate actually runs in, it loses reliably. Probability of SIGPIPE grows
with symbol-table size and with the match occurring early in the stream.

## Why WL passed and drone failed

- **WL** checks for the *absence* of PX4 symbols: `grep -E '…' || true` with **no `-q`**,
  reading to EOF. No early exit ⇒ no SIGPIPE ⇒ `printf` completes ⇒ correct.
- **drone** checks for the *presence* of symbols via `have()` = `grep -q`, which
  short-circuits ⇒ SIGPIPE ⇒ false "absent". And the drone gate had never run before
  (no DRP-AI to build the drone agent), so the bug stayed latent.

## Proposed fix

Replace the pipe with a here-string (no second process to receive SIGPIPE):

```sh
have() { grep -q -- "$1" <<<"$syms"; }
```

- Pure substring/regex match, identical semantics to today, minus the pipe.
- Verified: drone present-symbol → rc 0 (8/8); absent symbol → rc 1 (WL path intact).
- Alternative considered: `case "$syms" in *"$1"*) ... ;; esac` (pure-bash, no subprocess).
  Rejected as the primary because the gate's patterns are grep regexes
  (`px4_openamp_rpc_server|param_converter|PX4_RPC` in the WL branch) and a glob `case`
  would silently change matching semantics for the `|` alternation. The here-string keeps
  grep, so both branches stay consistent.

### §1 blast radius

- One line in `tools/check-agent-rpc-split.sh`. No effect on any built artifact.
- The WL `grep -E … || true` branch is untouched (already SIGPIPE-safe), but for symmetry
  it is worth confirming it never grows a `-q`.

---

## §2 — product-flag-leak guard: stale hard-coded core-TU list

After §1 unblocked the build, the next POST_BUILD guard failed:

```
FAIL: product macro leak into core TUs (product=drone):
  bridge/agent/core/px4_openamp_rpc_server.cpp   leaked pattern: -DENABLE_AI_CAMERA
  bridge/agent/core/param_converter.cpp          leaked pattern: -DENABLE_AI_CAMERA
```

`tools/check-product-flag-leak.py` classifies a TU as "core" by **path suffix**
(`CORE_FILE_SUFFIXES`) and asserts no product macro (`-DENABLE_AI_CAMERA`, …) reaches a
core TU. #4 **reassigned `px4_openamp_rpc_server.cpp` + `param_converter.cpp` to the drone
plugin target** (`agent_plugin_drone`, compiled WITH `-DENABLE_AI_CAMERA`) but left them
physically under `bridge/agent/core/` **and left them in `CORE_FILE_SUFFIXES`**. So the
guard correctly-by-its-own-rule flagged them — they carry a product macro while still being
classified as core by path. As with §1, this drone path had never run.

The files are genuinely plugin TUs now: `CustomXRCEAgent_core`'s source list excludes them,
and they live in `libagent_plugin_drone.a` (the nm split-gate proves they reach the drone
binary via the plugin).

**Fix (applied):** remove the two entries from `CORE_FILE_SUFFIXES`, with a comment
explaining why they are excluded. Result: `PASS: no product macro leaks in core TUs
(product=drone, 24 TUs scanned)`. WL unaffected (it never compiled these as core; its scan
already passed).

**Open question for codex (deliberately NOT fast-tracked):** the *cleaner* fix is to
physically relocate `px4_openamp_rpc_server.cpp` + `param_converter.cpp` out of
`bridge/agent/core/` into a plugin directory (e.g. `bridge/agent/plugins/drone/`) so the
on-disk layout matches the target assignment and a path-based guard is no longer misleading.
That is a larger refactor (CMake source paths, includes, the guard, PORTING.md) and is left
as a follow-up for codex to weigh vs. the minimal list-trim done here.

### §2 blast radius

- `CORE_FILE_SUFFIXES` shrinks by two entries. No effect on any built artifact; the guard
  simply stops misclassifying two plugin TUs as core.
- Risk surface: if either file were ever (wrongly) compiled into `CustomXRCEAgent_core`, the
  guard would no longer catch a product-macro leak on it. Mitigant: the nm split-gate + the
  core lib source list both already pin these as plugin-only; a regression would also trip
  the WL split-gate (WL must contain none of these symbols).

---

## Validation — DONE (host), 2026-06-09

Both fixes applied on `feat/4` and validated by a full drone agent build on this host
(DRP-AI present), then a clean restore:

1. ✅ Drone build **fully green**: `[rpc-split-gate] PASS(drone)`,
   `PASS: no product macro leaks in core TUs (drone, 24 TUs scanned)`,
   `check-agent-rpath PASS`, `SONAME+closure guard OK`, `quarantine guard OK`,
   final `CustomXRCEAgent (20641072 bytes)` survived (not deleted).
2. ✅ WL re-gated with the fixed split-gate on the existing WL binary → `PASS(wl)`.
3. ✅ Drone product repo restored to its pin (`caa8b33`); build artifacts are gitignored.

**Still gated on board power (unchanged by these fixes):** the drone `.141` runtime gate
(RPC param-load + `.ulog`-over-RPC + live `/fmu`), then merge `feat/4` → platform main and
re-pin drone & WL.

---

## Codex round 1 — REQUEST-CHANGES incorporated (2026-06-09, on top of `de07899`)

Codex (adversarial) returned REQUEST-CHANGES with 4 findings. All incorporated and
re-validated host-side (full green drone rebuild + WL re-gate):

- **P1 — split-gate did not prove the strong hooks won.** Symbol *presence* was insufficient:
  `agent_plugin_drone.cpp.o` is also pulled for non-RPC hooks, so PX4 symbols could be present
  while `custom_agent.cpp` still bound to the weak core no-ops. **Fix:** the gate now asserts
  the *binding* of `agent_plugin_rpc_{init,enqueue,shutdown}` — drone must be strong global
  `T`, WL must be weak `W`. Verified: drone hooks `T`, WL hooks `W`; a WL binary run through
  the drone branch now FAILs (negative control).
- **P1 — WL absence gate failed open on `nm` error.** `syms="$($NM … || true)"` let a broken
  `nm` yield an empty table → false `PASS(wl)` (repro: `NM=/bin/false … wl`). **Fix:** fail
  closed — `nm` must exit 0 *and* produce a non-empty defined-symbol table, else `exit 2`.
  Repro now returns rc 2.
- **P2 — flag-leak guard blinded a future core regression.** Path-suffix classification meant
  re-adding `px4_openamp_rpc_server.cpp`/`param_converter.cpp` to the core lib would go
  unnoticed. **Fix:** classify by **CMake target** (the `-o` object dir:
  `CustomXRCEAgent_core.dir/` + `CustomXRCEAgent.dir/` are neutral; `agent_plugin_*.dir/` is
  exempt). Verified: real drone/WL PASS; a synthetic entry compiling the px4 server under
  `CustomXRCEAgent_core.dir` with `-DENABLE_AI_CAMERA` now FAILs; empty/garbage db → `exit 2`.
- **P2 — stale `bridge/agent/core/PORTING.md`.** Still told integrators to compile the two
  moved files as core sources (and predated the plugin split — omitted `agent_plugin_noop.c`).
  **Fix:** replaced the source list with a target map (`CustomXRCEAgent_core` /
  `CustomXRCEAgent` / `agent_plugin_drone`) matching current reality.

Codex did **not** object to the here-string itself, and confirmed the `.141` runtime gate
must still assert: RPC param load/conversion, `.ulog` file RPC, live `/fmu` alongside RPC
traffic, no enqueue-failure logs, and a clean agent restart/shutdown.

**Open (deferred to codex's discretion, not done):** physically relocating the two files out
of `core/` into a plugin dir. The target-based guard makes this cosmetic rather than
correctness-critical now, so it remains a follow-up.

---

## Codex rounds 2–3 — flag-leak guard macro-parsing hardening

Re-reviewing the round-1 incorporation, codex found the flag-leak guard only matched some
macro-definition spellings and could be bypassed. Two more REQUEST-CHANGES, both fixed +
unit-tested (real drone/WL DBs stay PASS = in-build gate green):

- **Round 2 — `-D NAME` (split) bypass.** The guard flattened `arguments[]` with `' '.join`
  and regexed `-DNAME`, so GCC's space-separated `-D ENABLE_AI_CAMERA=1` slipped through.
  **Fix:** parse the invocation as TOKENS (`arguments[]` directly, else `shlex.split(command)`)
  via `parse_macros_and_obj()`; match forbidden patterns against macro NAMES.
- **Round 3 — other real macro spellings.** `-Wp,-D…`, `-Wp,-D,NAME`, `--define-macro[=| ]NAME`,
  `-Xpreprocessor -D … NAME`, and `@response` files all define the macro but were missed.
  **Fix:** `expand_tokens()` flattens `@response` files (relative to the entry `directory`,
  recursion-guarded), unwraps `-Wp,a,b` and `-Xpreprocessor ARG` (recursively, so an `@file`
  nested in `-Wp,` is expanded too); `parse_macros_and_obj()` now also recognises
  `--define-macro[=| ]`. A neutral TU with an **unreadable** `@response` file fails closed
  (`exit 2`) — can't prove no leak.

Verified (14 cases): real drone/WL PASS; every spelling above into a neutral TU FAILs; the
same spellings into an exempt plugin TU PASS; readable `@rsp` with a leak FAILs; unreadable
`@rsp` on a neutral TU → `exit 2`, on an exempt TU → PASS; combined `-DNAME` re-added to the
core lib still FAILs; quoted `-o` paths classified correctly.

- **Round 4 — unsafe `command.split()` fallback.** When `shlex.split(command)` raised on
  malformed shell quoting, the old fallback `command.split()` could leave a quote stuck to
  the macro name (so the forbidden pattern missed it) while `-o` still parsed → false PASS.
  **Fix:** removed the fallback; `tokens_of()` now propagates the `ValueError` and `check()`
  fails closed (`exit 2`) for that entry, exactly like malformed JSON / unreadable response.
  Verified: codex's malformed-quote repro → `exit 2`; well-formed command-form still
  PASS/FAIL correctly; real DBs PASS.
