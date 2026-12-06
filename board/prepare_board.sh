#!/bin/bash
# board/prepare_board.sh — CA55-only deploy (delegates to repo-root prepare_board.sh)
#
# For full board preparation (CR8 + CA55 + partitioning), use the root script:
#   cd .. && ./prepare_board.sh [OPTIONS] [COMMAND]
#
# This wrapper passes all arguments through with `ca55` as the default command,
# so existing callers that cd into board/ still work.

set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# If a command is given, pass it through; otherwise default to 'ca55'
if [[ $# -gt 0 && "$1" != --* ]]; then
    exec "$REPO/prepare_board.sh" "$@"
else
    exec "$REPO/prepare_board.sh" "$@" ca55
fi
