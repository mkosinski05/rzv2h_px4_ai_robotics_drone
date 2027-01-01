#!/usr/bin/env bash
# check-xrce-single-source.sh — single-source guard for the canonical Micro-XRCE-DDS-Agent.
#
# Asserts this platform repo carries EXACTLY ONE Micro-XRCE-DDS-Agent: the canonical
# third_party/Micro-XRCE-DDS-Agent submodule gitlink (mode 160000, 40-char SHA, renesas-rdk url),
# and NO re-vendored copy anywhere else (index OR a .gitmodules stanza). This is the platform side
# of the Step-4 unification guard (products run check-consume-platform-xrce.sh instead).
#
# A `branch=` on the canonical stanza is a WARNING only (the SHA gitlink is authoritative;
# Step 5 owns removing the branch= once the fork is release-tagged).
#
# Usage:  tools/check-xrce-single-source.sh        # run from the platform repo root
# Exit:   0 = PASS, non-zero = FAIL.
set -euo pipefail

CANON_PATH="third_party/Micro-XRCE-DDS-Agent"
fail() { echo "FAIL: $*" >&2; exit 1; }
warn() { echo "::warning::$*"; }

# 1) Index scan: the ONLY tracked Micro-XRCE-DDS-Agent path is the canonical one. The FIND is broad
#    (matches 'Micro-XRCE-DDS-Agent' anywhere — incl. a 'Micro-XRCE-DDS-Agent-fork/' sibling; never
#    matches '-Client'); the EXCLUDE is boundary-anchored to the exact canonical path (+ its children).
stray="$(git ls-files | { grep -F 'Micro-XRCE-DDS-Agent' || true; } | { grep -vE "^${CANON_PATH}(\$|/)" || true; })"
[ -z "$stray" ] || fail "tracked Micro-XRCE-DDS-Agent path(s) outside ${CANON_PATH}:"$'\n'"$stray"

# 2) Canonical path is a submodule gitlink pinned by a 40-char SHA.
entry="$(git ls-files -s -- "$CANON_PATH" || true)"
[ -n "$entry" ] || fail "${CANON_PATH} is not tracked"
read -r mode sha _ <<<"$entry"
[ "$mode" = "160000" ] || fail "${CANON_PATH} is not a submodule gitlink (mode=$mode)"
[[ "$sha" =~ ^[0-9a-f]{40}$ ]] || fail "${CANON_PATH} gitlink is not a 40-char SHA ($sha)"

# 3) .gitmodules: exactly ONE Micro-XRCE-DDS-Agent stanza (deduped to a single base — the canonical
#    stanza emits >=3 matching lines because its section NAME is the path), at the canonical path+url.
gm="$(git config -f .gitmodules --get-regexp '^submodule\.' 2>/dev/null || true)"
[ -n "$gm" ] || fail ".gitmodules has no submodule stanzas"
mapfile -t agent_bases < <(awk '/Micro-XRCE-DDS-Agent/{k=$1; sub(/\.[^.]*$/,"",k); print k}' <<<"$gm" | sort -u)
[ "${#agent_bases[@]}" -eq 1 ] \
  || fail "expected exactly one Micro-XRCE-DDS-Agent submodule stanza (found ${#agent_bases[@]}): ${agent_bases[*]:-none}"
base="${agent_bases[0]}"
bpath="$(git config -f .gitmodules --get "${base}.path" || true)"
burl="$(git config -f .gitmodules --get "${base}.url" || true)"
[ "$bpath" = "$CANON_PATH" ] || fail "Agent stanza path is '$bpath', expected ${CANON_PATH}"
# Exact canonical-url allowlist (the renesas-rdk fork via the SSH alias or github.com), not a loose suffix.
case "$burl" in
  github-renesas-sst:renesas-rdk/Micro-XRCE-DDS-Agent.git|\
  https://github.com/renesas-rdk/Micro-XRCE-DDS-Agent|\
  https://github.com/renesas-rdk/Micro-XRCE-DDS-Agent.git) : ;;
  *) fail "Agent stanza url '$burl' is not the canonical renesas-rdk/Micro-XRCE-DDS-Agent (allowed: github-renesas-sst:renesas-rdk/Micro-XRCE-DDS-Agent.git or https://github.com/renesas-rdk/Micro-XRCE-DDS-Agent[.git])" ;;
esac

bbr="$(git config -f .gitmodules --get "${base}.branch" || true)"
[ -z "$bbr" ] || warn "${CANON_PATH} has branch=${bbr} — the SHA gitlink is authoritative; Step 5 owns removing branch="

echo "PASS: single canonical Micro-XRCE-DDS-Agent @ ${sha} (${burl})"
