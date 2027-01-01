#!/usr/bin/env bash
# check-agent-runtime-closure.sh — DEPLOY PREFLIGHT (fail-closed) for a cross-built CustomXRCEAgent.
#
# The Docker/Ubuntu-24.04 sysroot links a NEWER runtime closure (glibc, libstdc++, OpenSSL, libjpeg)
# than older Yocto/Poky boards provide. Copying a newer libc/loader/libstdc++/OpenSSL into the board's
# agent_libs is NOT a safe compatibility workaround. This preflight compares the
# binary + the libs we will SHIP (FastDDS/FastCDR/microxrcedds_agent) against the TARGET board and:
#   - FAILS if the board's glibc or libstdc++ is older than the binary requires;
#   - FAILS if any DT_NEEDED resolves to a FORBIDDEN system lib (libc/ld/libstdc++/libssl/libcrypto)
#     that the board does not already provide (→ build against a board-matching sysroot instead);
#   - reports board-missing NON-system libs (e.g. libjpeg.so.8) that are OK to ship into agent_libs.
#
# Usage: check-agent-runtime-closure.sh <agent_binary> <micro_xrce_build_dir> <board-host> [ssh-user]
# Exit:  0 = deploy-safe (with the listed shippable extras) · non-zero = NOT deploy-safe.
set -euo pipefail

BIN="${1:?usage: $0 <agent_binary> <micro_xrce_build_dir> <board-host> [ssh-user]}"
XRCE_DIR="${2:?micro_xrce_build_dir (holds libfastdds/libfastcdr/libmicroxrcedds_agent)}"
HOST="${3:?board host}"
USER_="${4:-root}"
SSH="ssh -o ConnectTimeout=8 -o StrictHostKeyChecking=no ${USER_}@${HOST}"
RE="$(command -v aarch64-poky-linux-readelf 2>/dev/null || command -v aarch64-linux-gnu-readelf 2>/dev/null || command -v readelf)"

log(){ echo "[closure] $*"; }
die(){ echo "[closure] FAIL: $*" >&2; exit 1; }
[ -f "$BIN" ] || die "binary not found: $BIN"
[ -n "$RE" ] || die "no readelf available"

# Libs we ship into /home/root/agent_libs (the SuperBuild output) — these need not be on the board.
mapfile -t SHIP_FILES < <(find "$XRCE_DIR" -maxdepth 3 \( -name 'libfastdds.so.*' -o -name 'libfastcdr.so.*' -o -name 'libmicroxrcedds_agent.so.*' \) -type f 2>/dev/null)
SHIPPED_SONAMES=" libfastdds libfastcdr libmicroxrcedds_agent "   # by stem
# Never ship these as a compat shim — they must come from the board (fail-closed if too old).
FORBIDDEN="libc.so libld-linux ld-linux-aarch64.so libstdc++.so libssl.so libcrypto.so libm.so libgcc_s.so libpthread.so libdl.so"

ver_max(){ grep -oE "$1"'_[0-9]+\.[0-9]+(\.[0-9]+)?' | sed -E "s/$1"'_//' | sort -V | tail -1; }

# ---- required versions (binary + shipped libs) ----
REQ_GLIBC="$( { "$RE" -V "$BIN" "${SHIP_FILES[@]}" 2>/dev/null; } | ver_max GLIBC )"
REQ_GLIBCXX="$( { "$RE" -V "$BIN" "${SHIP_FILES[@]}" 2>/dev/null; } | ver_max GLIBCXX )"
log "binary requires: GLIBC>=${REQ_GLIBC:-?}  GLIBCXX>=${REQ_GLIBCXX:-none}"

# ---- board-provided versions ----
BOARD_GLIBC="$($SSH 'l=$(ls /lib/libc.so.6 /usr/lib/libc.so.6 2>/dev/null|head -1); strings -a "$l" 2>/dev/null' 2>/dev/null | ver_max GLIBC || true)"
BOARD_GLIBCXX="$($SSH 'l=$(ls /lib/libstdc++.so.6 /usr/lib/libstdc++.so.6 2>/dev/null|head -1); strings -a "$l" 2>/dev/null' 2>/dev/null | ver_max GLIBCXX || true)"
log "board provides : GLIBC=${BOARD_GLIBC:-?}  GLIBCXX=${BOARD_GLIBCXX:-?}"

newer(){ [ "$(printf '%s\n%s\n' "$1" "$2" | sort -V | tail -1)" = "$2" ]; }  # newer A B  → true if B>=A
[ -n "$REQ_GLIBC" ]   && [ -n "$BOARD_GLIBC" ]   && { newer "$REQ_GLIBC" "$BOARD_GLIBC"     || die "board glibc $BOARD_GLIBC < required $REQ_GLIBC — build against a board-matching sysroot"; }
[ -n "$REQ_GLIBCXX" ] && [ -n "$BOARD_GLIBCXX" ] && { newer "$REQ_GLIBCXX" "$BOARD_GLIBCXX" || die "board libstdc++ GLIBCXX $BOARD_GLIBCXX < required $REQ_GLIBCXX — build against a board-matching sysroot"; }

# ---- DT_NEEDED closure ----
mapfile -t NEEDED < <( { "$RE" -d "$BIN" "${SHIP_FILES[@]}" 2>/dev/null; } | grep NEEDED | grep -oE '\[[^]]+\]' | tr -d '[]' | sort -u )
RC=0; SHIP_EXTRA=()
for so in "${NEEDED[@]}"; do
  stem="${so%%.so*}"
  case " $SHIPPED_SONAMES " in *" $stem "*) continue;; esac          # we ship it
  on_board="$($SSH "ls /usr/lib/$so /lib/$so /usr/lib/aarch64-linux-gnu/$so 2>/dev/null | head -1" 2>/dev/null || true)"
  if [ -n "$on_board" ]; then continue; fi
  forbidden=0; for f in $FORBIDDEN; do case "$so" in ${f}*) forbidden=1;; esac; done
  if [ "$forbidden" = 1 ]; then echo "[closure] FAIL: board missing system lib '$so' — DO NOT ship it; build against a board-matching sysroot"; RC=1
  else echo "[closure] SHIP: board missing '$so' (non-system) — OK to stage into agent_libs"; SHIP_EXTRA+=("$so"); fi
done

[ "$RC" = 0 ] || die "runtime closure NOT satisfiable by shipping non-system libs alone (see FAIL lines)"
if [ "${#SHIP_EXTRA[@]}" -gt 0 ]; then log "PASS — deploy-safe; stage these extras into agent_libs: ${SHIP_EXTRA[*]}"
else log "PASS — deploy-safe; no extra libs needed beyond the shipped FastDDS/FastCDR/agent set"; fi
