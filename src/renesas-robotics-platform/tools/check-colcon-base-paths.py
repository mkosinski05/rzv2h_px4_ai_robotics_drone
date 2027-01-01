#!/usr/bin/env python3
"""Fail if a colcon base-path set contains duplicate ROS package names.

During the additive migration window both an old (`ros/`) and a new (`ca55/app/...`) copy of a
package can transiently exist. `tools/build.sh` must only ever pass ONE of them; this guard
asserts the resolved base-path set has no duplicate package names. It does NOT police ad-hoc
manual `colcon build --base-paths .` invocations — those are unsupported during the window.
"""
import argparse
import os
import sys
import xml.etree.ElementTree as ET


def pkg_names(base):
    found = []
    for root, dirs, files in os.walk(base):
        if "COLCON_IGNORE" in files:
            dirs[:] = []
            continue
        if "package.xml" in files:
            try:
                name = ET.parse(os.path.join(root, "package.xml")).getroot().findtext("name")
            except ET.ParseError:
                name = None
            if name:
                found.append((name.strip(), root))
    return found


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("base_paths", nargs="+")
    a = ap.parse_args()

    seen = {}
    dup = False
    for b in a.base_paths:
        if not os.path.isdir(b):
            print(f"check-colcon-base-paths: base path not a directory: {b}", file=sys.stderr)
            return 2
        for name, loc in pkg_names(b):
            if name in seen:
                print(f"DUPLICATE package '{name}':\n    {seen[name]}\n    {loc}", file=sys.stderr)
                dup = True
            else:
                seen[name] = loc

    if dup:
        print("check-colcon-base-paths: FAIL (duplicate packages in resolved base paths)",
              file=sys.stderr)
        return 1
    print(f"check-colcon-base-paths: OK ({len(seen)} unique packages "
          f"across {len(a.base_paths)} base paths)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
