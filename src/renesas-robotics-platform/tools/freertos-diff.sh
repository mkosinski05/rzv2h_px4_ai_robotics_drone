#!/usr/bin/env bash
# freertos-diff.sh — byte + semantic diff between platform freertos-port and a product's
# in-repo freertos_posix copy.
#
# STATUS: the WL drift gate is RETIRED. WL deleted its local src/freertos_posix (freertos-port
# unification Step F) and now consumes the platform shim via the git submodule, so this script
# graceful-skips (exit 0) when the WL copy is absent — there is no active WL byte-diff gate.
# The machinery is kept as historical tooling and can be repurposed if the drone/PX4 CR8 (the
# likely real shim consumer) is evaluated separately and keeps a local copy.
#
# Usage:
#   freertos-diff.sh [--bootstrap] [<wl-repo-root>]
#
#   --bootstrap   Capture the current diff as the new expected-diff.txt baseline
#                 and exit 0. Use this once after a known-good classification.
#                 Default mode fails if expected-diff.txt is missing.
#
# If <wl-repo-root> is not given, defaults to WL_REPO env var, or
# ../wheel_legged_robot relative to the platform repo root.
#
# Exit codes:
#   0  — no unexpected divergence (output matches expected-diff.txt)
#   1  — unexpected divergence found (or baseline missing in gate mode)
#   2  — usage error / missing directory
#
# CI runs this on every PR that touches either repo's freertos-port or
# freertos_posix tree. Paths in expected-diff.txt are repo-relative
# (normalised) so the baseline is portable across CI agents and worktrees.
#
# Classifying a divergence:
#   a) cosmetic — pick platform copy as canonical; fix WL to match
#   b) WL-specific behavior — productise via build flag in this repo
#   c) bug fix on one side — port to the other in a separate PR
# Each classification must be its own PR per plan §Phase 5.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PLATFORM_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

# Parse flags
BOOTSTRAP=0
WL_ROOT=""
for arg in "$@"; do
    case "${arg}" in
        --bootstrap) BOOTSTRAP=1 ;;
        *) WL_ROOT="${arg}" ;;
    esac
done

# Resolve WL repo root
if [[ -z "${WL_ROOT}" ]]; then
    if [[ -n "${WL_REPO:-}" ]]; then
        WL_ROOT="${WL_REPO}"
    else
        WL_ROOT="$(cd "${PLATFORM_ROOT}/../wheel_legged_robot" 2>/dev/null && pwd)" || true
    fi
fi

if [[ -z "${WL_ROOT}" || ! -d "${WL_ROOT}" ]]; then
    echo "ERROR: WL repo not found. Pass path as first arg or set WL_REPO env var." >&2
    echo "       Expected: ${PLATFORM_ROOT}/../wheel_legged_robot" >&2
    exit 2
fi

PLATFORM_SHIM="${PLATFORM_ROOT}/cr8/freertos-port/posix-shim"
PLATFORM_PORT="${PLATFORM_ROOT}/cr8/freertos-port/portable"
WL_SOURCE="${WL_ROOT}/src/freertos_posix/source"
WL_PORT="${WL_ROOT}/src/freertos_posix/portable"
EXPECTED_DIFF="${PLATFORM_ROOT}/cr8/cr8/freertos-port/expected-diff.txt"

# Platform dirs must exist.
for d in "${PLATFORM_SHIM}" "${PLATFORM_PORT}"; do
    if [[ ! -d "$d" ]]; then
        echo "ERROR: platform directory not found: $d" >&2
        exit 2
    fi
done

# WL drift gate RETIRED (Step F): WL deleted its local src/freertos_posix and now consumes
# the platform shim via the git submodule (src/renesas-robotics-platform), so there is no local copy to
# diff. The submodule gitlink is the guard (tools/check-platform-pin.sh enforces the pin).
# (The Step-A include/ comparison + vendor-dir excludes were removed here with the WL copy.)
if [[ ! -d "${WL_SOURCE}" ]]; then
    echo "freertos-diff: WL has no local src/freertos_posix — it consumes rzv2h-platform"
    echo "  freertos-port via the git submodule. WL drift gate retired; nothing to compare."
    exit 0
fi
[[ -d "${WL_PORT}" ]] || { echo "ERROR: WL has src/freertos_posix/source but not ${WL_PORT}" >&2; exit 2; }

# ── Helper: normalize diff output to repo-relative paths ─────────────────────
# Replace absolute paths with paths relative to their respective repo roots so
# the baseline is portable across machines, CI agents, and worktrees.
# Paths are escaped before use in sed to handle metacharacters (dots, pluses,
# parens, etc.) that appear in typical CI checkout paths like /home/runner/work.
_escape_for_sed() {
    # Escape backslash first, then the sed delimiter | , then regex metacharacters
    printf '%s' "$1" | sed 's/[\\|&]/\\&/g; s/[.+?*^$()\[\]{}]/\\&/g'
}
normalize_diff() {
    local _p
    local _w
    _p="$(_escape_for_sed "${PLATFORM_ROOT}/")"
    _w="$(_escape_for_sed "${WL_ROOT}/")"
    sed -e "s|${_p}||g" -e "s|${_w}||g"
}

# ── Byte diff ─────────────────────────────────────────────────────────────────
echo "=== freertos-diff: byte diff ==="
echo "  platform posix-shim : ${PLATFORM_SHIM}"
echo "  WL source           : ${WL_SOURCE}"
echo "  platform portable   : ${PLATFORM_PORT}"
echo "  WL portable         : ${WL_PORT}"
echo ""

RAW_DIFF="$(
    diff -rq --exclude='*.md' --exclude='VERSION' \
        "${PLATFORM_SHIM}" "${WL_SOURCE}" 2>/dev/null || true
    diff -rq --exclude='*.md' --exclude='VERSION' \
        "${PLATFORM_PORT}" "${WL_PORT}" 2>/dev/null || true
)"

NORM_DIFF="$(echo "${RAW_DIFF}" | normalize_diff | sed '/^$/d')"

if [[ -z "${NORM_DIFF}" ]]; then
    echo "Byte diff: IDENTICAL (excluding .md / VERSION files)"
    exit 0
fi

echo "Byte diff (repo-relative):"
echo "${NORM_DIFF}"

# ── Bootstrap mode ────────────────────────────────────────────────────────────
if [[ "${BOOTSTRAP}" -eq 1 ]]; then
    echo ""
    echo "Bootstrap: writing new baseline to ${EXPECTED_DIFF}"
    echo "${NORM_DIFF}" > "${EXPECTED_DIFF}"
    echo "Done. Commit expected-diff.txt and run without --bootstrap to gate."
    exit 0
fi

# ── Gate mode: fail-closed when baseline is missing ──────────────────────────
if [[ ! -f "${EXPECTED_DIFF}" ]]; then
    echo ""
    echo "FAIL: ${EXPECTED_DIFF} does not exist." >&2
    echo "      Run with --bootstrap to capture the initial baseline, classify" >&2
    echo "      each delta, commit expected-diff.txt, then re-run without --bootstrap." >&2
    exit 1
fi

EXPECTED="$(cat "${EXPECTED_DIFF}" | sed '/^$/d')"

if [[ "${NORM_DIFF}" == "${EXPECTED}" ]]; then
    echo ""
    echo "Byte diff: matches expected-diff baseline — no unexpected divergence."
    exit 0
fi

# Show what's new vs baseline
echo ""
echo "=== UNEXPECTED DIVERGENCE (diff vs expected baseline) ==="
diff <(echo "${EXPECTED}") <(echo "${NORM_DIFF}") || true
echo ""
echo "FAIL: freertos-port and freertos_posix diverged beyond the known baseline."
echo "Classify each new delta (cosmetic / WL-specific / bug-fix), update"
echo "cr8/freertos-port/expected-diff.txt, and open a PR per plan §Phase 5."
exit 1
