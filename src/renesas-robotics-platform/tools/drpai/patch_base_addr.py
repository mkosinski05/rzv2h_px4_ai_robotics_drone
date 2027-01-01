#!/usr/bin/env python3
"""Patch the DRP-AI Translator base-address bug in compiled artifacts.

The DRP-AI Translator emits the base address 0x2400000000 in its output; it must be 0x00 before the
artifact runs on the board or inference fails silently. This rewrites the little-endian 5/8-byte
encodings of 0x24_0000_0000 -> 0 in-place. Text/JSON artifacts have no such bytes (no-op).

Usage: patch_base_addr.py <artifact> [<artifact> ...]
Idempotent; exits 0 even if nothing to patch. Reports how many occurrences were rewritten per file.
"""
import sys

# 0x2400000000 little-endian, padded to common widths used by the translator output.
NEEDLES = [
    (0x2400000000).to_bytes(8, "little"),  # 00 00 00 00 24 00 00 00
    (0x2400000000).to_bytes(5, "little"),  # 00 00 00 00 24
]
REPL = {8: (0).to_bytes(8, "little"), 5: (0).to_bytes(5, "little")}


def patch(path):
    try:
        with open(path, "rb") as f:
            data = f.read()
    except OSError as e:
        print(f"[patch_base_addr] skip {path}: {e}", file=sys.stderr)
        return 0
    total = 0
    for needle in NEEDLES:
        n = data.count(needle)
        if n:
            data = data.replace(needle, REPL[len(needle)])
            total += n
    if total:
        with open(path, "wb") as f:
            f.write(data)
        print(f"[patch_base_addr] {path}: patched {total} base-address occurrence(s)")
    return total


def main():
    if len(sys.argv) < 2:
        print("usage: patch_base_addr.py <artifact> [<artifact> ...]", file=sys.stderr)
        return 2
    for p in sys.argv[1:]:
        patch(p)
    return 0


if __name__ == "__main__":
    sys.exit(main())
