#!/usr/bin/env python3
# scan-core-headers.py — fallback scanner when ripgrep (rg) is not available.
#
# Used by ca55/agent/CMakeLists.txt as a configure-time check that
# CustomXRCEAgent_core public headers do not reference product macros.
#
# Usage: scan-core-headers.py <dir>
#   Exit 1 (no match) = PASS  (matches grep/rg convention: 0=found, 1=not found)
#   Exit 0 (match found) = FAIL
#   Prints matching lines to stdout on FAIL.
#
# Pattern: \b(WL_|DRONE_|ENABLE_AI_CAMERA)
# Applies to all .h, .hpp, .c, .cpp files under <dir>.
#
# Requires Python 3.6+ with stdlib only.
import sys
import os
import re

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: scan-core-headers.py <dir>", file=sys.stderr)
        sys.exit(2)

    scan_dir = sys.argv[1]
    pattern = re.compile(r'\b(WL_|DRONE_|ENABLE_AI_CAMERA)')
    extensions = {'.h', '.hpp', '.c', '.cpp'}

    matches = []
    for root, _dirs, files in os.walk(scan_dir):
        for fname in files:
            ext = os.path.splitext(fname)[1]
            if ext not in extensions:
                continue
            fpath = os.path.join(root, fname)
            try:
                with open(fpath, 'r', encoding='utf-8', errors='replace') as f:
                    for lineno, line in enumerate(f, 1):
                        if pattern.search(line):
                            matches.append(f"{fpath}:{lineno}: {line.rstrip()}")
            except OSError:
                pass

    if matches:
        print('\n'.join(matches))
        sys.exit(0)   # found → CMake FAIL (NOT EQUAL 1)
    else:
        sys.exit(1)   # not found → CMake PASS (EQUAL 1)
