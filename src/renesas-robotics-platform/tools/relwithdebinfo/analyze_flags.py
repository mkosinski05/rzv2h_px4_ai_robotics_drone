#!/usr/bin/env python3
"""PR-R2 per-TU effective-flags digest (RelWithDebInfo migration gate).

Analyzes ALL C and C++ TUs of a compile_commands.json (asm excluded): effective opt
level (last -O* wins; explicit -O0 distinguished from no-flag), -DNDEBUG, -fcheck-new,
'-g3' token presence and effective last -g* level. Fail-closed on empty/unparseable
entries and (in enforce modes) on TUs with no recognized opt flag.

Family shapes (characterized on the real validated builds, 2026-06-11):
- Debug: opt ∈ {-Og, explicit -O0}; NO -DNDEBUG; NO -fcheck-new; '-g3' token present.
- RelWithDebInfo: opt == -O2 on every C/C++ TU; -DNDEBUG present; '-g3' token present;
  C++ TUs additionally -fcheck-new.
- BOTH families: px4-tree TUs carry a trailing '-g' (px4_add_common_flags common
  block) AFTER the build-type row's '-g3' → effective debug level is 2 px4-side in
  both families (pre-existing, family-neutral). The gate therefore requires the '-g3'
  TOKEN (family row applied) + last -g* != -g0, not "effective -g3".

Usage: analyze_flags.py <compile_commands.json> <label>
         [--expect-relwithdebinfo|--expect-debug] [--digest]
--digest prints "DIGEST=<md5>" over the sorted normalized per-TU rows — a stable
build-provenance digest for BUILD_TYPE_STAMP.
Enforce modes exit 1 on any violation.
"""
import json, sys, shlex, hashlib

OPTS = ('-O0', '-O1', '-O2', '-O3', '-Os', '-Og', '-Ofast')
CXX_EXT = ('.cpp', '.cc', '.cxx')

def parse(db_path):
    db = json.load(open(db_path))
    rows = []
    for e in db:
        f = e['file']
        if f.endswith(CXX_EXT): lang = 'c++'
        elif f.endswith('.c'): lang = 'c'
        else: continue  # asm etc.
        c = e.get('command')
        toks = shlex.split(c) if c else list(e.get('arguments', []))
        if not toks:
            print(f"FAIL-CLOSED: empty command for {f}"); sys.exit(2)
        opt = None; chk = False; nd = False; g3 = False; lastg = None
        for t in toks:
            if t in OPTS: opt = t
            elif t == '-fcheck-new': chk = True
            elif t == '-DNDEBUG': nd = True
            elif t == '-g3': g3 = True; lastg = '-g3'
            elif t == '-g' or (t.startswith('-g') and t[2:].isdigit()) or t.startswith('-ggdb'):
                lastg = t
        rows.append((f, lang, opt, chk, nd, g3, lastg))
    return rows

def summarize(rows, label):
    n = len(rows)
    ncxx = sum(1 for r in rows if r[1] == 'c++')
    o2 = sum(1 for r in rows if r[2] == '-O2')
    og = sum(1 for r in rows if r[2] == '-Og')
    o0 = sum(1 for r in rows if r[2] == '-O0')
    noflag = sum(1 for r in rows if r[2] is None)
    chk = sum(1 for r in rows if r[3])
    nd = sum(1 for r in rows if r[4])
    g3 = sum(1 for r in rows if r[5])
    print(f"[{label}] TUs={n} (C++={ncxx} C={n-ncxx})  opt: -O2={o2} -Og={og} "
          f"explicit-O0={o0} no-flag={noflag}  fcheck-new={chk}  NDEBUG={nd}  g3-token={g3}")

def violations(rows, mode):
    bad = []
    for f, lang, opt, chk, nd, g3, lastg in rows:
        why = []
        if lastg == '-g0': why.append('debug info disabled (-g0)')
        if not g3: why.append('-g3 token missing')
        if mode == 'relwithdebinfo':
            if opt != '-O2': why.append(f'opt={opt}')
            if not nd: why.append('-DNDEBUG missing')
            if lang == 'c++' and not chk: why.append('-fcheck-new missing')
        elif mode == 'debug':
            if opt not in ('-Og', '-O0'): why.append(f'opt={opt} (Debug allows -Og / explicit -O0)')
            if nd: why.append('-DNDEBUG present')
            if chk: why.append('-fcheck-new present')
        if why: bad.append((f, '; '.join(why)))
    return bad

def digest(rows):
    lines = sorted(f"{f}|{lang}|{opt}|{chk}|{nd}|{g3}|{lastg}"
                   for f, lang, opt, chk, nd, g3, lastg in rows)
    return hashlib.md5('\n'.join(lines).encode()).hexdigest()

if __name__ == '__main__':
    path, label = sys.argv[1], sys.argv[2]
    args = sys.argv[3:]
    mode = 'relwithdebinfo' if '--expect-relwithdebinfo' in args else \
           'debug' if '--expect-debug' in args else None
    rows = parse(path)
    summarize(rows, label)
    if '--digest' in args:
        print(f"DIGEST={digest(rows)}")
    if mode:
        bad = violations(rows, mode)
        for f, why in bad[:20]:
            print(f"  VIOLATION: {f}: {why}")
        if bad:
            print(f"FAIL: {len(bad)} TUs violate the {mode} family shape")
            sys.exit(1)
        print(f"PASS: all C/C++ TUs match the {mode} family shape")
