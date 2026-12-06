#!/usr/bin/env bash
# check-consume-platform-xrce.sh — consume-platform guard for an RZ/V2H product repo.
#
# Asserts this product carries NO Micro-XRCE-DDS-Agent copy (it consumes the ONE canonical agent via
# the renesas-robotics-platform submodule at src/renesas-robotics-platform), and that it hard-pins the platform by a 40-char
# SHA gitlink with NO floating `branch=`. The CR8-side Micro-XRCE-DDS-Client submodule is unrelated and
# allowed (it never matches "-Agent").
#
# Self-contained on purpose: product CI does NOT clone the private src/renesas-robotics-platform submodule, so this
# guard only inspects the product's own index + .gitmodules (no platform checkout required).
# This is the product side of the Step-4 unification guard (the platform runs check-xrce-single-source.sh).
#
# Usage:  tools/check-consume-platform-xrce.sh     # run from the product repo root
# Exit:   0 = PASS, non-zero = FAIL.
set -euo pipefail

PLATFORM_PATH="src/renesas-robotics-platform"
fail() { echo "FAIL: $*" >&2; exit 1; }

# 1) No tracked Micro-XRCE-DDS-Agent anywhere (broad substring; "-Client" never matches "-Agent").
hit="$(git ls-files | { grep -F 'Micro-XRCE-DDS-Agent' || true; })"
[ -z "$hit" ] || fail "tracked Micro-XRCE-DDS-Agent path(s) — consume it via ${PLATFORM_PATH}, do not vendor:"$'\n'"$hit"

# 2) .gitmodules: no stanza referencing Micro-XRCE-DDS-Agent (catches a stanza added before any gitlink),
#    inspecting VALUES not just key-names. All git-config no-match exits (1) are treated as PASS.
gm="$(git config -f .gitmodules --get-regexp '^submodule\.' 2>/dev/null || true)"
[ -n "$gm" ] || fail ".gitmodules missing or has no submodule stanzas (expected ${PLATFORM_PATH})"
if grep -qF 'Micro-XRCE-DDS-Agent' <<<"$gm"; then
  fail ".gitmodules references Micro-XRCE-DDS-Agent (products must not vendor the agent):"$'\n'"$(grep -F 'Micro-XRCE-DDS-Agent' <<<"$gm")"
fi

# 3) Platform pin: resolve the stanza by PATH (require exactly one), assert NO branch= (hard-pin).
mapfile -t secs < <(awk -v w="$PLATFORM_PATH" '$1 ~ /\.path$/ && $2==w {print $1}' <<<"$gm")
[ "${#secs[@]}" -eq 1 ] || fail "expected exactly one .gitmodules stanza with path=${PLATFORM_PATH} (found ${#secs[@]})"
base="${secs[0]%.path}"
br="$(git config -f .gitmodules --get "${base}.branch" || true)"
[ -z "$br" ] || fail "${PLATFORM_PATH} has branch=${br} — hard-pin the platform by SHA (no floating ref)"

# 4) The pin is a submodule gitlink at a 40-char SHA.
entry="$(git ls-files -s -- "$PLATFORM_PATH" || true)"
[ -n "$entry" ] || fail "${PLATFORM_PATH} is not tracked (expected a submodule gitlink)"
read -r mode sha _ <<<"$entry"
[ "$mode" = "160000" ] || fail "${PLATFORM_PATH} is not a submodule gitlink (mode=$mode)"
[[ "$sha" =~ ^[0-9a-f]{40}$ ]] || fail "${PLATFORM_PATH} gitlink is not a 40-char SHA ($sha)"

echo "PASS: no vendored Micro-XRCE-DDS-Agent; ${PLATFORM_PATH} hard-pinned @ ${sha}"
