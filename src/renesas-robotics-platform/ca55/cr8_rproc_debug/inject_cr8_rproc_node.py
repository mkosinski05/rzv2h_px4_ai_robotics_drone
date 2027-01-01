#!/usr/bin/env python3
"""
inject_cr8_rproc_node.py — add the `cr8_0` remoteproc node to an RDK RZ/V2H DTB.

Project-agnostic: works on any RZ/V2H RDK DTB (drone, robot, arm, dog, hand) because it
DISCOVERS the cpg/sysc phandles by their compatible strings instead of hard-coding them.
The injected node lets the out-of-tree rz_cr8_rproc.ko bind and expose remoteproc1=cr8_0
so CR8 firmware can be reloaded from CA55 without a CA55 reboot.

The node is INERT unless rz_cr8_rproc.ko is loaded (an unbound platform device), so the
augmented DTB is safe to use as the project's DEFAULT DTB (production keeps U-Boot cold-boot).

Deliberately MINIMAL (see ca55/cr8_rproc_debug/README.md for why each is omitted):
  - no clocks/power-domains  (cpg has no cr8 clock IDs -> genpd attach -ENOENT -> probe fail)
  - no resets                (never acquired; CR8 bring-up is CPG-regmap pokes)
  - no memory-region         (those are the live agent vring/buffer -> stop() must not touch them)
  - rsc_table reg = 4KB      (not 16MB, which would overlap MHU/vrings/buffer)

Usage:
  ./inject_cr8_rproc_node.py <in.dtb> <out.dtb> [--dtc /path/to/dtc]
Idempotent: refuses if the DTB already has a renesas,rz-cr8 node.
"""
import argparse
import re
import shutil
import subprocess
import sys
import tempfile
import os

CR8_REG = ("<0x00 0x8180000 0x00 0x80000 0x00 0x12040000 0x00 0x3ffff "
           "0x00 0x40800000 0x00 0x1000000 0x00 0x42f00000 0x00 0x1000>")
CR8_REG_NAMES = '"cr8_0_sram3\\0cr8_0_tcm\\0cr8_0_ddr\\0cr8_0_rsc_table"'


def find_dtc(explicit):
    if explicit:
        return explicit
    for c in ("dtc",
              "/opt/toolchains/poky/3.1.31/sysroots/x86_64-pokysdk-linux/usr/bin/dtc"):
        if shutil.which(c) or os.path.exists(c):
            return c
    sys.exit("dtc not found; pass --dtc")


def decompile(dtc, dtb):
    return subprocess.run([dtc, "-I", "dtb", "-O", "dts", dtb],
                          check=True, capture_output=True, text=True).stdout


def phandle_for_compatible(dts, compat_substr):
    """Find the `phandle = <0xNN>;` of the first node whose compatible contains compat_substr."""
    # iterate node-ish blocks: a 'compatible = "...";' followed (within the node) by 'phandle = <..>;'
    for m in re.finditer(r'compatible\s*=\s*"([^;]*)";', dts):
        if compat_substr in m.group(1):
            tail = dts[m.end():m.end() + 2000]
            pm = re.search(r'phandle\s*=\s*<(0x[0-9a-fA-F]+)>;', tail)
            if pm:
                return pm.group(1)
    return None


def find_block(dts, header_regex):
    """Return (start, end) span of a node block matched by header_regex (matches the `name {` line),
    using brace matching from the opening brace."""
    hm = re.search(header_regex, dts)
    if not hm:
        return None
    i = dts.index("{", hm.start())
    depth = 0
    for j in range(i, len(dts)):
        if dts[j] == "{":
            depth += 1
        elif dts[j] == "}":
            depth -= 1
            if depth == 0:
                # include up to the ';' after '}'
                k = dts.index(";", j)
                return (hm.start(), k + 1)
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("in_dtb")
    ap.add_argument("out_dtb")
    ap.add_argument("--dtc", default=None)
    args = ap.parse_args()
    dtc = find_dtc(args.dtc)

    dts = decompile(dtc, args.in_dtb)

    if "renesas,rz-cr8" in dts:
        sys.exit("DTB already contains a renesas,rz-cr8 node — nothing to do.")

    cpg = phandle_for_compatible(dts, "renesas,r9a09g057-cpg")
    sysc = phandle_for_compatible(dts, "renesas,r9a09g057-sys")
    if not cpg or not sysc:
        sys.exit(f"could not discover cpg/sysc phandles (cpg={cpg} sysc={sysc}); "
                 "is this an RZ/V2H RDK DTB?")

    # Anchor: insert right after the cm33 rproc node (same parent /soc). All RDK multi-os
    # DTBs carry it. Fall back to error with guidance if absent.
    cm33 = find_block(dts, r'\n(\t*)cm33 \{')
    if not cm33:
        sys.exit("no cm33 node found to anchor insertion; adjust script for this DTB layout.")

    indent = "\t\t"  # cm33 sits at 2 tabs under /soc in RDK DTBs
    node = (
        f"\n{indent}cr8_0 {{\n"
        f'{indent}\tcompatible = "renesas,rz-cr8";\n'
        f"{indent}\treg = {CR8_REG};\n"
        f"{indent}\treg-names = {CR8_REG_NAMES};\n"
        f"{indent}\trenesas,rz-core = <0x01>;\n"
        f"{indent}\trenesas,rz-cpg = <{cpg}>;\n"
        f"{indent}\trenesas,rz-sysc = <{sysc}>;\n"
        f"{indent}\trenesas,rz-rsctbl = <0x42f00000>;\n"
        f'{indent}\tstatus = "okay";\n'
        f"{indent}}};\n"
    )

    out_dts = dts[:cm33[1]] + node + dts[cm33[1]:]

    with tempfile.NamedTemporaryFile("w", suffix=".dts", delete=False) as f:
        f.write(out_dts)
        tmp = f.name
    try:
        subprocess.run([dtc, "-I", "dts", "-O", "dtb", "-o", args.out_dtb, tmp],
                       check=True, capture_output=True, text=True)
    finally:
        os.unlink(tmp)

    print(f"OK: injected cr8_0 (cpg={cpg}, sysc={sysc}) -> {args.out_dtb}")


if __name__ == "__main__":
    main()
