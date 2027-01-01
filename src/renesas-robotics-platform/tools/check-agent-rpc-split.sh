#!/usr/bin/env bash
# check-agent-rpc-split.sh — #4 core/plugin split link-time gate.
#
# Asserts the PX4 RPC server landed ONLY in the drone binary AND that the strong
# agent_plugin_rpc_* hooks (drone plugin) actually beat the weak no-ops (core) — NOT
# relying on static-archive lucky-pull. Two independent discriminators:
#   (1) hook BINDING: the three agent_plugin_rpc_* hooks resolved by custom_agent.cpp.
#         drone: must be strong global `T` (the drone plugin's strong defs won).
#         wl:    must be weak `W` (the core no-ops, since WL implements no RPC server).
#       This is the real proof — px4 symbols can be present (pulled for non-RPC hooks)
#       while custom_agent still binds to the weak no-ops, so symbol-presence alone is
#       insufficient.
#   (2) PX4 server payload:
#         drone: px4_openamp_rpc_server_init_async + a px4_param_converter symbol present.
#         wl:    NO px4_openamp_rpc_server / param_converter / PX4_RPC symbol present.
#
# Usage: check-agent-rpc-split.sh <CustomXRCEAgent-binary> <drone|wl>
set -euo pipefail
BIN="${1:?usage: check-agent-rpc-split.sh <binary> <drone|wl>}"
PRODUCT="${2:?usage: check-agent-rpc-split.sh <binary> <drone|wl>}"
NM="${NM:-nm}"

[ -f "$BIN" ] || { echo "[rpc-split-gate] binary not found: $BIN" >&2; exit 1; }

# Fail CLOSED on a broken/missing nm: if nm errors (e.g. wrong cross-nm,
# not on PATH, or a stripped/garbage binary) the old `|| true` swallowed it and the WL
# "absence" check then passed on an EMPTY table — a false PASS. Require nm to succeed and
# the defined-symbol table to be non-empty before trusting any presence/absence result.
if ! syms="$("$NM" -C "$BIN" 2>/dev/null)"; then
  echo "[rpc-split-gate] FAIL: nm ('$NM') failed on $BIN — failing closed (cannot prove the split)" >&2
  exit 2
fi
if ! grep -qE '^[0-9a-fA-F]+ [A-Za-z] ' <<<"$syms"; then
  echo "[rpc-split-gate] FAIL: '$NM' produced no defined symbols for $BIN — failing closed" >&2
  exit 2
fi

# NB: here-string, NOT `printf … | grep -q`. Under `set -o pipefail`, grep -q exits 0 on
# the first match and closes the pipe, so printf gets SIGPIPE (141) and pipefail propagates
# it — making a PRESENT symbol look absent on large symbol tables (the drone binary has
# ~3600 syms; WL dodged it because its checks scan for ABSENT syms and never short-circuit).
have()      { grep -q -- "$1" <<<"$syms"; }
# Binding of a C-linkage symbol (nm letter in column 2): `T`=strong global, `W`=weak.
is_strong() { grep -qE "^[0-9a-fA-F]+ T $1\$" <<<"$syms"; }
is_weak()   { grep -qE "^[0-9a-fA-F]+ [Ww] $1\$" <<<"$syms"; }

RPC_HOOKS=(agent_plugin_rpc_init agent_plugin_rpc_enqueue agent_plugin_rpc_shutdown)

case "$PRODUCT" in
  drone)
    fail=0
    # (1) hook binding: each RPC hook must be a STRONG global — proves the drone plugin's
    # strong def won over core's weak no-op (not merely that px4 code is somewhere linked).
    for h in "${RPC_HOOKS[@]}"; do
      is_strong "$h" \
        || { echo "[rpc-split-gate] FAIL(drone): $h is not a strong global 'T' — the weak core no-op won (strong drone hook not linked)"; fail=1; }
    done
    # (2) PX4 server payload present.
    have 'px4_openamp_rpc_server_init_async' \
      || { echo "[rpc-split-gate] FAIL(drone): px4_openamp_rpc_server_init_async absent — PX4 RPC server not linked"; fail=1; }
    have 'px4_param_converter' \
      || { echo "[rpc-split-gate] FAIL(drone): px4_param_converter symbol absent — param_converter.cpp not linked into the drone plugin"; fail=1; }
    [ "$fail" -eq 0 ] && echo "[rpc-split-gate] PASS(drone): strong agent_plugin_rpc_* hooks won; PX4 RPC server + param converter linked via the drone plugin"
    exit "$fail"
    ;;
  wl)
    fail=0
    # (1) hook binding: each RPC hook must be the WEAK core no-op (WL implements no RPC
    # server). A strong 'T' here would mean WL accidentally pulled a real RPC implementation.
    for h in "${RPC_HOOKS[@]}"; do
      is_weak "$h" \
        || { echo "[rpc-split-gate] FAIL(wl): $h is not the weak core no-op 'W' (WL pulled a strong RPC hook?)"; fail=1; }
    done
    # (2) no PX4 server payload.
    hits="$(grep -E 'px4_openamp_rpc_server|param_converter|PX4_RPC' <<<"$syms" || true)"
    if [ -n "$hits" ]; then
      echo "[rpc-split-gate] FAIL(wl): PX4 RPC/param symbols leaked into the WL binary:"
      printf '%s\n' "$hits" | sed 's/^/    /'
      fail=1
    fi
    [ "$fail" -eq 0 ] && echo "[rpc-split-gate] PASS(wl): RPC hooks are weak core no-ops; no PX4 RPC/param symbols (core is product-neutral)"
    exit "$fail"
    ;;
  *)
    echo "[rpc-split-gate] unknown product '$PRODUCT' (expected drone|wl)" >&2; exit 2;;
esac
