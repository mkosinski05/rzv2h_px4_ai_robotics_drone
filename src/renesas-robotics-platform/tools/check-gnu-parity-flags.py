#!/usr/bin/env python3
"""GNU-branch parity semantic gate (GCCRZ finding follow-up).

The RZ/V2H cross toolchain forces COMPILER_ID=GCCRZ (cross.cmake), which makes
px4_add_common_flags skip its entire GNU branch. The branch's flags are restored
EXPLICITLY as GNU_PARITY_FLAGS in the toolchain INIT, and the ekf2 per-target stack
detector is restored in px4 src/modules/ekf2/CMakeLists.txt (GCCRZ added to the
COMPILER_ID guard). analyze_flags.py only enforces the build-type FAMILY shape
(-O/-DNDEBUG/-g3/-fcheck-new); it does NOT notice if a parity flag is dropped and the
tree rebuilt. This gate is the missing policy check: it
fails closed if any parity flag disappears or the ekf2 detector regresses.

What it asserts on a compile_commands.json (C/C++ TUs only; asm and non-source custom
-command entries are excluded — that exclusion is also why the honest TU count is 115
top-level, not the raw 116):

  ALWAYS  every C/C++ TU carries ALL of:
            -fno-builtin-printf -fno-strength-reduce -Wformat=1
            -Wunused-but-set-variable -Wno-format-truncation -Wno-stringop-truncation

  --kind px4        the __PX4_FREERTOS stack-overflow detector
                    (-Wframe-larger-than=8192 -Wstack-usage=8192) is present on EVERY
                    modules__ekf2 target TU (count must be > 0 — fail closed if the
                    target vanished), and on NO other TU (scope guard: catches an
                    accidental "fix" that broadens the detector globally via
                    GNU_PARITY_FLAGS). This per-target detector is the ONLY frame-size
                    guard active on the FreeRTOS build (px4_add_module's generic one is
                    nuttx-gated), so losing it is a silent safety regression.

  --kind toplevel   NO TU carries the ekf2 detector (the top-level firmware app has no
                    ekf2 sources).

Usage: check-gnu-parity-flags.py <compile_commands.json> <label> --kind {px4|toplevel}
Exit 0 = PASS, 1 = violations, 2 = fail-closed (empty/unparseable/missing TUs).
"""
import json, sys, shlex

PARITY_FLAGS = [
    '-fno-builtin-printf', '-fno-strength-reduce', '-Wformat=1',
    '-Wunused-but-set-variable', '-Wno-format-truncation', '-Wno-stringop-truncation',
]
EKF2_DETECTOR = ['-Wframe-larger-than=8192', '-Wstack-usage=8192']
CXX_EXT = ('.cpp', '.cc', '.cxx')
EKF2_TARGET_MARK = 'modules__ekf2.dir/'


def tokens(entry):
    c = entry.get('command')
    toks = shlex.split(c) if c else list(entry.get('arguments', []))
    return toks


def load_tus(db_path):
    """Return [(file, output, set(tokens))] for C/C++ TUs only; fail-closed."""
    try:
        db = json.load(open(db_path))
    except Exception as e:  # noqa: BLE001
        print(f"FAIL-CLOSED: cannot read {db_path}: {e}")
        sys.exit(2)
    tus = []
    for e in db:
        f = e.get('file', '')
        if not (f.endswith(CXX_EXT) or f.endswith('.c')):
            continue  # asm / custom-command .obj entries / non-source
        toks = tokens(e)
        if not toks:
            print(f"FAIL-CLOSED: empty command for {f}")
            sys.exit(2)
        tus.append((f, e.get('output', ''), set(toks)))
    if not tus:
        print(f"FAIL-CLOSED: no C/C++ TUs in {db_path}")
        sys.exit(2)
    return tus


def main():
    if len(sys.argv) < 3 or '--kind' not in sys.argv:
        print(__doc__)
        sys.exit(2)
    db_path, label = sys.argv[1], sys.argv[2]
    kind = sys.argv[sys.argv.index('--kind') + 1]
    if kind not in ('px4', 'toplevel'):
        print(f"FAIL-CLOSED: --kind must be px4|toplevel (got {kind})")
        sys.exit(2)

    tus = load_tus(db_path)
    ncxx = sum(1 for f, _out, _toks in tus if f.endswith(CXX_EXT))
    violations = []

    # ── parity flags on every C/C++ TU ──
    missing_parity = 0
    for f, _out, toks in tus:
        miss = [fl for fl in PARITY_FLAGS if fl not in toks]
        if miss:
            missing_parity += 1
            violations.append(f"{f}: missing parity flag(s): {' '.join(miss)}")

    # ── ekf2 stack detector ──
    ekf2_tus = [(f, toks) for f, out, toks in tus if EKF2_TARGET_MARK in out]
    ekf2_covered = sum(1 for _f, toks in ekf2_tus if all(fl in toks for fl in EKF2_DETECTOR))
    out_of_scope = [(f, out) for f, out, toks in tus
                    if EKF2_TARGET_MARK not in out
                    and any(fl in toks for fl in EKF2_DETECTOR)]

    if kind == 'px4':
        if not ekf2_tus:
            violations.append("ekf2 detector: NO modules__ekf2 target TU found "
                              "(target vanished — fail closed)")
        for f, toks in ekf2_tus:
            miss = [fl for fl in EKF2_DETECTOR if fl not in toks]
            if miss:
                violations.append(f"{f}: modules__ekf2 TU missing detector: {' '.join(miss)}")
        for f, out in out_of_scope:
            violations.append(f"{f}: ekf2 detector flag present OUTSIDE modules__ekf2 "
                              f"(over-broadened scope): {out}")
    else:  # toplevel
        for f, _toks in ekf2_tus:
            violations.append(f"{f}: modules__ekf2 target TU present in the top-level build "
                              f"(unexpected — the top-level firmware app has no ekf2 sources)")
        for f, out in out_of_scope:
            violations.append(f"{f}: ekf2 detector flag present in top-level build "
                              f"(should be ekf2-only): {out}")

    print(f"[{label}] kind={kind} C/C++ TUs={len(tus)} (C++={ncxx} C={len(tus)-ncxx})  "
          f"parity-complete={len(tus)-missing_parity}/{len(tus)}  "
          f"ekf2(modules__ekf2)={ekf2_covered}/{len(ekf2_tus)}  out-of-scope={len(out_of_scope)}")

    if violations:
        for v in violations[:25]:
            print(f"  VIOLATION: {v}")
        if len(violations) > 25:
            print(f"  ... and {len(violations) - 25} more")
        print(f"FAIL: {len(violations)} GNU-parity violation(s) in {label}")
        sys.exit(1)
    print(f"PASS: {label} carries all parity flags"
          + (f" + ekf2 detector ({ekf2_covered} TUs, scoped)" if kind == 'px4'
             else " + no ekf2-detector leak"))


if __name__ == '__main__':
    main()
