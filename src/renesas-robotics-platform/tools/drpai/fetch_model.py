#!/usr/bin/env python3
"""DRP-AI model fetch + lock validation (Phase 8b).

Models are stored as metadata-only in git: model.lock.yaml + preprocess.json + postprocess.json +
README.md are committed; the compiled binaries under artifacts/<target>/ are git-ignored and fetched
here by URI + sha256.

Subcommands:
  validate-lock --offline      Validate every models/**/model.lock.yaml (schema + target/runtime +
                               non-zero sha256 + the config files exist). No download. Empty/none → pass.
                               This is the platform-CI gate (PR-fast, no secrets, no big downloads).
  fetch [--lock <path>] [--target T]   Download each artifact (uri → file under the lock's dir),
                               verify sha256, then patch the DRP-AI base address. Integration/release lane.
"""
import argparse
import glob
import hashlib
import os
import subprocess
import sys

try:
    import yaml
except ImportError:
    sys.stderr.write("fetch_model: PyYAML required\n")
    sys.exit(2)

PLATFORM_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
MODELS_DIR = os.path.join(PLATFORM_ROOT, "models")
ZERO_SHA = "0" * 64
REQUIRED_RUNTIME = ("tvm", "drpai_translator", "mera")


def _lock_paths(lock):
    if lock:
        return [lock]
    return sorted(glob.glob(os.path.join(MODELS_DIR, "**", "model.lock.yaml"), recursive=True))


def _validate_one(path, target, allow_stub, errors):
    d = os.path.dirname(path)
    try:
        doc = yaml.safe_load(open(path, encoding="utf-8")) or {}
    except yaml.YAMLError as e:
        errors.append(f"{path}: invalid YAML: {e}")
        return
    for k in ("model", "version", "target", "artifact_root", "runtime", "configs", "artifacts"):
        if k not in doc:
            errors.append(f"{path}: missing key '{k}'")
    if target and doc.get("target") != target:
        errors.append(f"{path}: target '{doc.get('target')}' != requested '{target}'")
    rt = doc.get("runtime", {}) or {}
    for r in REQUIRED_RUNTIME:
        if not rt.get(r):
            errors.append(f"{path}: runtime.{r} missing")
    for cfg in (doc.get("configs", {}) or {}).values():
        if not os.path.isfile(os.path.join(d, cfg)):
            errors.append(f"{path}: config file missing: {cfg}")
    arts = doc.get("artifacts", []) or []
    if not arts:
        errors.append(f"{path}: no artifacts listed")
    for i, a in enumerate(arts):
        if not all(k in a for k in ("file", "uri", "sha256")):
            errors.append(f"{path}: artifacts[{i}] needs file/uri/sha256")
            continue
        sha = str(a["sha256"]).lower()
        if len(sha) != 64 or any(c not in "0123456789abcdef" for c in sha):
            errors.append(f"{path}: artifacts[{i}].sha256 not a 64-hex digest")
        elif sha == ZERO_SHA and not allow_stub:
            errors.append(f"{path}: artifacts[{i}].sha256 is all-zero (stub) — fill real sha or pass --allow-stub")


def cmd_validate(a):
    locks = _lock_paths(a.lock)
    if not locks:
        print("fetch_model validate-lock: OK (no model.lock.yaml present — no-op)")
        return 0
    errors = []
    for p in locks:
        _validate_one(p, a.target, a.allow_stub, errors)
    if errors:
        print("fetch_model validate-lock: FAIL", file=sys.stderr)
        for e in errors:
            print(f"  - {e}", file=sys.stderr)
        return 1
    print(f"fetch_model validate-lock: OK ({len(locks)} lock(s) valid)")
    return 0


def _sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def cmd_fetch(a):
    import urllib.request
    locks = _lock_paths(a.lock)
    if not locks:
        print("fetch_model fetch: no locks — nothing to do")
        return 0
    patcher = os.path.join(os.path.dirname(os.path.realpath(__file__)), "patch_base_addr.py")
    rc = 0
    for path in locks:
        d = os.path.dirname(path)
        doc = yaml.safe_load(open(path, encoding="utf-8")) or {}
        if a.target and doc.get("target") != a.target:
            continue
        for art in doc.get("artifacts", []) or []:
            dest = os.path.join(d, art["file"])
            os.makedirs(os.path.dirname(dest), exist_ok=True)
            print(f"fetch {art['uri']} -> {os.path.relpath(dest, PLATFORM_ROOT)}")
            try:
                urllib.request.urlretrieve(art["uri"], dest)
            except Exception as e:  # noqa: BLE001
                print(f"  FAIL download: {e}", file=sys.stderr)
                rc = 1
                continue
            got = _sha256(dest)
            if got != str(art["sha256"]).lower():
                print(f"  FAIL sha256: got {got} want {art['sha256']}", file=sys.stderr)
                rc = 1
                continue
            # base-address patch on binary artifacts (no-op on text)
            subprocess.run([sys.executable, patcher, dest], check=False)
    return rc


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    v = sub.add_parser("validate-lock")
    v.add_argument("--offline", action="store_true")
    v.add_argument("--lock", default="")
    v.add_argument("--target", default="")
    v.add_argument("--allow-stub", action="store_true")
    v.set_defaults(func=cmd_validate)
    f = sub.add_parser("fetch")
    f.add_argument("--lock", default="")
    f.add_argument("--target", default="")
    f.set_defaults(func=cmd_fetch)
    a = ap.parse_args()
    return a.func(a)


if __name__ == "__main__":
    sys.exit(main())
