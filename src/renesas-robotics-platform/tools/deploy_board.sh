#!/usr/bin/env bash
# Unified board deployer entry (PR-U1) — thin wrapper over tools/deploy_board.py.
# Usage: tools/deploy_board.sh <product> <ca55|cr8|all|pack|stage-closure>
#          [--host H] [--user U] [--dry-run] [--product-root DIR]
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PRODUCT="${1:?usage: deploy_board.sh <product> <mode> [--host H] [--user U] [--dry-run] [--product-root DIR]}"
MODE="${2:?mode required: ca55|cr8|all|pack|stage-closure}"
shift 2
ROOT="${RZV_PRODUCT_ROOT:-$PWD}"
ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --product-root) ROOT="$2"; shift 2 ;;
    *) ARGS+=("$1"); shift ;;
  esac
done
exec python3 "$SCRIPT_DIR/deploy_board.py" --product "$PRODUCT" --product-root "$ROOT" "${ARGS[@]+"${ARGS[@]}"}" "$MODE"
