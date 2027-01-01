#!/usr/bin/env python3
# check-product-flag-leak.py — per-TU product macro leak detector.
#
# Parses compile_commands.json and checks that translation units belonging to the
# product-NEUTRAL targets do NOT receive any product-specific -D flags:
#   - CustomXRCEAgent_core  (the core static lib — must compile identically for any product)
#   - CustomXRCEAgent       (the executable; only custom_agent.cpp, which must stay neutral)
# Plugin targets (agent_plugin_drone / agent_plugin_wl) and tool targets are EXEMPT — they
# are where product macros (-DENABLE_AI_CAMERA, …) legitimately live.
#
# Classification is by CMAKE TARGET (the compiler's `-o` object path), NOT by source-file
# path. #4 moved px4_openamp_rpc_server.cpp + param_converter.cpp into the drone
# plugin while they physically stayed under ca55/agent/core/; a path-based classifier
# mis-flagged them. Keying off the object output dir is correct regardless of where a source
# file lives, and — crucially — still catches the regression of re-adding those files to the
# core lib (their object would then land under CustomXRCEAgent_core.dir and be checked).
#
# Usage: check-product-flag-leak.py <compile_commands.json> --product <drone|wl>
#
# Exit 0 = PASS (no leaks found)
# Exit 1 = FAIL (prints offending TUs and flags)
# Exit 2 = ERROR (could not classify any TU — fail closed)
#
# CI is the authoritative gate; this script is also wired into the CMake
# build as a post-build convenience check (see ca55/agent/CMakeLists.txt).
#
# Requires Python 3.6+ with stdlib only (no third-party packages).
import sys
import json
import re
import os
import shlex
import argparse

# Macro NAMES that must NOT be -D'd into product-neutral TUs. Matched against the macro
# name (the part after -D, before any '='), token-aware so both `-DNAME` and `-D NAME` (and
# `-DNAME=val`) are caught — a flattened-string + `-DNAME` regex missed `-D NAME`.
FORBIDDEN_MACRO_PATTERNS = [
    re.compile(r'^ENABLE_AI_CAMERA$'),
    re.compile(r'^WL_\w+$'),
    re.compile(r'^DRONE_\w+$'),
]

# CMake object-output dirs whose TUs must be product-neutral. Matched as substrings of the
# `-o` object path. NB: 'CustomXRCEAgent.dir/' is NOT a substring of 'CustomXRCEAgent_core.dir/'
# (the latter has '_core' before '.dir'), so the two are distinct.
NEUTRAL_TARGET_DIRS = [
    'CMakeFiles/CustomXRCEAgent_core.dir/',
    'CMakeFiles/CustomXRCEAgent.dir/',
]

def tokens_of(entry: dict):
    """Compile invocation as a TOKEN list — never a flattened string. Prefer the
    structured `arguments` array; else shlex-split `command` so quoting is honored.

    Raises ValueError if `command` has malformed shell quoting. The caller MUST fail closed
    a naive `command.split()` fallback can leave a quote stuck to a macro
    name (so the forbidden-macro pattern misses it) while -o still parses → a false PASS."""
    args = entry.get('arguments')
    if isinstance(args, list) and args:
        return [str(a) for a in args]
    command = entry.get('command', '')
    if not command:
        return []
    return shlex.split(command)  # may raise ValueError → caller fails closed


def expand_tokens(tokens, base_dir, depth=0):
    """Flatten the token stream so the -D/-o scanner sees every real macro definition.
    Expands @response files (relative to base_dir), and unwraps the preprocessor
    pass-throughs -Wp,a,b,c and -Xpreprocessor ARG into plain tokens. Returns
    (flat_tokens, had_unreadable_response)."""
    out = []
    unreadable = False
    i, n = 0, len(tokens)
    while i < n:
        t = tokens[i]
        if t.startswith('@'):
            path = t[1:]
            fpath = path if os.path.isabs(path) else os.path.join(base_dir, path)
            if depth < 5 and os.path.isfile(fpath):
                try:
                    with open(fpath, 'r', encoding='utf-8', errors='replace') as rf:
                        sub, u = expand_tokens(shlex.split(rf.read()), base_dir, depth + 1)
                    out.extend(sub); unreadable = unreadable or u
                except Exception:
                    unreadable = True
            else:
                unreadable = True
            i += 1; continue
        if t == '-Xpreprocessor' and i + 1 < n:
            out.append(tokens[i + 1]); i += 2; continue
        if t.startswith('-Wp,'):
            # Recurse so an @response or further pass-through inside -Wp, is also expanded.
            sub, u = expand_tokens([p for p in t[len('-Wp,'):].split(',') if p],
                                   base_dir, depth + 1)
            out.extend(sub); unreadable = unreadable or u; i += 1; continue
        out.append(t); i += 1
    return out, unreadable


def parse_macros_and_obj(tokens):
    """Walk (already-expanded) tokens; return (macro_names, obj_path). Recognises every
    macro-definition spelling GCC/Clang accept: -DNAME, -D NAME, -DNAME=val, and the long
    form --define-macro[=| ]NAME[=val]. macro_names is the part before '=' so forbidden-NAME
    patterns match regardless of value. Object from -oPATH / -o PATH."""
    macros = []
    obj = None
    i, n = 0, len(tokens)
    while i < n:
        t = tokens[i]
        if t == '-D' and i + 1 < n:
            macros.append(tokens[i + 1].split('=', 1)[0]); i += 2; continue
        if t.startswith('-D') and len(t) > 2:
            macros.append(t[2:].split('=', 1)[0]); i += 1; continue
        if t == '--define-macro' and i + 1 < n:
            macros.append(tokens[i + 1].split('=', 1)[0]); i += 2; continue
        if t.startswith('--define-macro='):
            macros.append(t[len('--define-macro='):].split('=', 1)[0]); i += 1; continue
        if t == '-o' and i + 1 < n:
            obj = tokens[i + 1]; i += 2; continue
        if t.startswith('-o') and len(t) > 2:
            obj = t[2:]; i += 1; continue
        i += 1
    return macros, obj


def neutral_target_dir(obj):
    """If obj belongs to a product-neutral target, return that target dir, else None."""
    if obj is None:
        return None
    norm = obj.replace('\\', '/')
    for d in NEUTRAL_TARGET_DIRS:
        if d in norm:
            return d
    return None


def forbidden_macros(macro_names):
    """Subset of macro_names that match a forbidden product-macro pattern."""
    return [m for m in macro_names
            if any(p.search(m) for p in FORBIDDEN_MACRO_PATTERNS)]


def check(compile_commands_path: str, product: str) -> int:
    if not os.path.isfile(compile_commands_path):
        print(f"ERROR: compile_commands.json not found: {compile_commands_path}",
              file=sys.stderr)
        return 2

    with open(compile_commands_path, 'r', encoding='utf-8') as f:
        try:
            db = json.load(f)
        except json.JSONDecodeError as e:
            print(f"ERROR: malformed compile_commands.json: {e}", file=sys.stderr)
            return 2

    failures = []
    neutral_scanned = 0
    for entry in db:
        base_dir = entry.get('directory', '') or '.'
        try:
            raw = tokens_of(entry)
        except ValueError:
            # Malformed shell quoting in `command` — cannot tokenize safely, so we cannot
            # prove the TU is leak-free. Fail closed.
            print(f"ERROR: cannot lex command for TU {entry.get('file','<?>')} "
                  f"(malformed quoting) — failing closed", file=sys.stderr)
            return 2
        toks, unreadable_response = expand_tokens(raw, base_dir)
        macros, obj = parse_macros_and_obj(toks)
        if obj is None:
            # Fail closed: an entry we cannot classify might be a neutral TU we'd skip
            # silently. The agent build always emits `-o`; a missing one is a real anomaly.
            print(f"ERROR: cannot determine -o object for TU {entry.get('file','<?>')} "
                  f"— failing closed", file=sys.stderr)
            return 2
        if neutral_target_dir(obj) is None:
            continue
        neutral_scanned += 1
        if unreadable_response:
            # A neutral TU whose @response file we couldn't read may hide a -D — fail closed.
            print(f"ERROR: neutral TU {entry.get('file','<?>')} has an unreadable @response "
                  f"file; cannot prove no macro leak — failing closed", file=sys.stderr)
            return 2
        leaks = forbidden_macros(macros)
        if leaks:
            failures.append((entry.get('file', obj), obj, leaks))

    if neutral_scanned == 0:
        # No neutral TU seen at all => wrong/empty compile_commands.json. Fail closed
        # rather than emit a vacuous PASS.
        print("ERROR: no product-neutral TUs (CustomXRCEAgent[_core]) found in "
              f"compile_commands.json — failing closed", file=sys.stderr)
        return 2

    if failures:
        print(f"FAIL: product macro leak into product-neutral TUs (product={product}):")
        for fpath, obj, leaks in failures:
            print(f"  {fpath}")
            print(f"    object: {obj}")
            for m in leaks:
                print(f"    leaked macro: -D{m}")
        return 1

    print(f"PASS: no product macro leaks in product-neutral TUs (product={product}, "
          f"{neutral_scanned} neutral TUs scanned of {len(db)} total)")
    return 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Check product macro leaks in neutral TUs')
    parser.add_argument('compile_commands', help='Path to compile_commands.json')
    parser.add_argument('--product', required=True, choices=['drone', 'wl'],
                        help='Product variant being checked')
    args = parser.parse_args()
    sys.exit(check(args.compile_commands, args.product))
