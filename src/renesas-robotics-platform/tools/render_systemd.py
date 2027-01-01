#!/usr/bin/env python3
"""Render the common systemd unit templates (ca55/app/common/systemd/*.service.in) for a product.

Phase 7b: DRY-RUN by default — prints rendered units to stdout for review/diff against the product's
current units. The actual on-board unit install happens at the 7c product cutover (deploy).

Substitution: @VAR@ placeholders in each template are filled from products/<product>.yaml
`systemd_vars[<template-basename>]` (+ ${...} from the product/platform roots). Templates to render
come from the product's `systemd_templates:` list.

Usage:
  tools/render_systemd.py --product drone [--product-root <repo>] [--out <dir>]
"""
import argparse
import os
import re
import sys

try:
    import yaml
except ImportError:
    sys.stderr.write("render_systemd: PyYAML required\n")
    sys.exit(2)

PLATFORM_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
PLACEHOLDER = re.compile(r"@([A-Z_][A-Z0-9_]*)@")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--product", required=True)
    ap.add_argument("--product-root", default=os.environ.get("PRODUCT_ROOT", ""))
    ap.add_argument("--out", default="", help="output dir (default: stdout, dry-run)")
    a = ap.parse_args()

    ypath = os.path.join(PLATFORM_ROOT, "products", f"{a.product}.yaml")
    if not os.path.isfile(ypath):
        sys.stderr.write(f"no product yaml: {ypath}\n")
        return 2
    doc = yaml.safe_load(open(ypath, encoding="utf-8")) or {}
    templates = doc.get("systemd_templates") or []
    sysvars = doc.get("systemd_vars") or {}

    def rz(s):
        s = str(s).replace("${PLATFORM_ROOT}", PLATFORM_ROOT)
        if "${PRODUCT_ROOT}" in s:
            s = s.replace("${PRODUCT_ROOT}", a.product_root or "${PRODUCT_ROOT}")
        return s

    rc = 0
    for tmpl_rel in templates:
        tmpl = rz(tmpl_rel)
        tmpl = tmpl if os.path.isabs(tmpl) else os.path.join(PLATFORM_ROOT, tmpl)
        base = os.path.basename(tmpl)
        rendered_name = base[:-3] if base.endswith(".in") else base  # foo.service.in -> foo.service
        if not os.path.isfile(tmpl):
            sys.stderr.write(f"template missing: {tmpl}\n")
            rc = 1
            continue
        text = open(tmpl, encoding="utf-8").read()
        varmap = {k: rz(v) for k, v in (sysvars.get(base, {}) or {}).items()}

        missing = []

        def sub(m):
            key = m.group(1)
            if key not in varmap:
                missing.append(key)
                return m.group(0)
            return varmap[key]

        out = PLACEHOLDER.sub(sub, text)
        # drop blank lines left by empty placeholders (e.g. EXTRA_UNIT_DIRECTIVES="")
        out = "\n".join(ln for ln in out.splitlines() if ln.strip() != "") + "\n"
        if missing:
            sys.stderr.write(f"{base}: unfilled placeholders {sorted(set(missing))} "
                             f"(add to products/{a.product}.yaml systemd_vars['{base}'])\n")
            rc = 1
            continue
        if a.out:
            os.makedirs(a.out, exist_ok=True)
            dest = os.path.join(a.out, rendered_name)
            open(dest, "w", encoding="utf-8").write(out)
            print(f"rendered {rendered_name} -> {dest}")
        else:
            print(f"# ===== {rendered_name} (dry-run, product={a.product}) =====")
            print(out)
    return rc


if __name__ == "__main__":
    sys.exit(main())
