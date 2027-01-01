#!/usr/bin/env python3
"""PR-R1 null-check sweep (RelWithDebInfo migration evidence, reproducible).

Scans a full `arm-none-eabi-objdump -d` listing for every plain-new call site
(`bl ... <_Znwj>` / `<_Znaj>`) and reports whether a null test (cbz/cbnz/cmp #0)
appears within the next WINDOW instructions, attributing no-check sites to their
containing function. Triage heuristic: acceptable for R1 classification,
NOT a proof of runtime reachability (throwing operator new).

Usage:
  arm-none-eabi-objdump -d firmware.elf > full_disasm.txt
  sweep_null_checks.py full_disasm.txt
"""
import re, sys, bisect
from collections import Counter

WINDOW = 5

def main(path):
    lines = open(path, errors='replace').read().splitlines()
    funcs = []
    for l in lines:
        m = re.match(r'^([0-9a-f]{8}) <(.+)>:$', l)
        if m: funcs.append((int(m.group(1), 16), m.group(2)))
    funcs.sort()
    addrs = [f[0] for f in funcs]
    sites = []
    for i, l in enumerate(lines):
        if re.search(r'bl\t[0-9a-f]+ <_Znwj>|bl\t[0-9a-f]+ <_Znaj>', l):
            win = lines[i+1:i+1+WINDOW]
            has = any(re.search(r'cbz\tr\d|cbnz\tr\d|cmp\tr\d+, #0', w) for w in win)
            addr = l.split(':')[0].strip()
            sites.append((addr, has))
    total = len(sites)
    checked = sum(1 for _, h in sites if h)
    print(f"plain-new call sites: {total}; null-test within {WINDOW} insns: {checked}; without: {total-checked}")
    cnt = Counter()
    for a, h in sites:
        if h: continue
        i = bisect.bisect_right(addrs, int(a, 16)) - 1
        cnt[funcs[i][1] if i >= 0 else '?'] += 1
    print("no-check sites by containing function:")
    for f, c in cnt.most_common():
        print(f"  {c:3d}  {f}")

if __name__ == '__main__':
    main(sys.argv[1])
