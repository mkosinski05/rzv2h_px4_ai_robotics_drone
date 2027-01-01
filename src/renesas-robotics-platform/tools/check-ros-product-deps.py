#!/usr/bin/env python3
"""Boundary guard for the namespaced app catalog (deep scan).

Rule:
  * ca55/app/common/**            must NOT reference any product-exclusive stack
                             (px4_msgs, MAVLink, Gazebo/Ignition, WL firmware/product headers).
  * ca55/app/products/<p>/**      MAY reference a product-exclusive stack, but ONLY if it is declared
                             in products/<p>.yaml (external_ros.packages[].package,
                             external_non_ros.vendor_includes[].name, or external_source_roots keys).

Scans more than package.xml: package.xml depends, CMakeLists.txt (find_package /
target_link_libraries / include_directories), source #include lines, and launch refs.
This is the ROS analogue of tools/check-product-flag-leak.py (agent core guard).

SCALABILITY NOTE (generalize before a 3rd/4th robot): the guard is
MARKER-based — EXCLUSIVE lists concrete product stacks (PX4/MAVLink/Gazebo/Ignition). This is
sufficient for the current two products, but it does NOT generically stop `ca55/app/common` from
#including a future product-owned header rooted under some product's `external_source_roots`.
The robust form is source-root-based: for each `ca55/app/common` dep-context line, resolve includes and
fail if any path falls under ANY product's declared `external_source_roots` / product tree. Add that
when onboarding product #3 (and keep the marker list as a fast first pass).
"""
import os
import re
import sys

try:
    import yaml
except ImportError:
    sys.stderr.write("check-ros-product-deps: PyYAML required\n")
    sys.exit(2)

PLATFORM_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))

# Product-exclusive markers → human label. Matched case-insensitively as word-ish tokens.
EXCLUSIVE = {
    r"px4_msgs": "px4_msgs",
    r"mavlink": "MAVLink",
    r"gazebo": "Gazebo",
    r"ignition": "Ignition",
    r"\bgz[_-]": "gz (Gazebo)",
}

SCAN_EXT = (".xml", ".txt", ".cmake", ".cpp", ".cc", ".cxx", ".c",
            ".hpp", ".hh", ".h", ".py", ".launch", ".yaml", ".yml")


def declared_tokens_for(product):
    """Lowercased set of tokens a product is allowed to reference, from products/<p>.yaml."""
    ypath = os.path.join(PLATFORM_ROOT, "products", f"{product}.yaml")
    tokens = set()
    if not os.path.isfile(ypath):
        return tokens
    doc = yaml.safe_load(open(ypath, encoding="utf-8")) or {}
    for p in (doc.get("external_ros", {}) or {}).get("packages", []) or []:
        if p.get("package"):
            tokens.add(p["package"].lower())
    for v in (doc.get("external_non_ros", {}) or {}).get("vendor_includes", []) or []:
        if v.get("name"):
            tokens.add(v["name"].lower())
    for k in (doc.get("external_source_roots", {}) or {}):
        tokens.add(k.lower())
    return tokens


def dep_context(fpath, text):
    """Return only the DEPENDENCY-context portion of a file, so prose/comments that merely
    mention a product stack (e.g. 'no px4_msgs dependency') don't false-positive. Matches
    the dependency contexts: package.xml depends, CMake find_package/link/include, source #includes,
    launch package/executable refs."""
    base = os.path.basename(fpath)
    lines = text.splitlines()
    if base == "package.xml":
        # match dependency TAGS (<depend>, <build_depend>, <exec_depend>, ...), not the prose
        # word "dependency" in <description>.
        return "\n".join(l for l in lines if "depend>" in l.lower())
    if base == "CMakeLists.txt" or fpath.endswith(".cmake"):
        keys = ("find_package", "target_link_libraries", "ament_target_dependencies",
                "ament_export_dependencies", "include_directories", "target_include_directories",
                "rosidl_target_interfaces", "rosidl_generate_interfaces", "link_directories")
        return "\n".join(l for l in lines if any(k in l for k in keys))
    if fpath.endswith((".cpp", ".cc", ".cxx", ".c", ".hpp", ".hh", ".h")):
        return "\n".join(l for l in lines if l.lstrip().startswith("#include"))
    if fpath.endswith((".py", ".launch", ".xml")):
        keys = ("package=", "executable=", "FindPackageShare", "get_package_share")
        return "\n".join(l for l in lines if any(k in l for k in keys))
    # .yaml/.yml/other config: scan as-is (rarely prose; config values are meaningful refs)
    return text


def scan_dir(base):
    """Yield (filepath, label, token_regex) for each exclusive marker found in a dep context."""
    hits = []
    for root, dirs, files in os.walk(base):
        if "COLCON_IGNORE" in files:
            dirs[:] = []
            continue
        for fn in files:
            if not fn.endswith(SCAN_EXT):
                continue
            fpath = os.path.join(root, fn)
            try:
                text = open(fpath, encoding="utf-8", errors="ignore").read()
            except OSError:
                continue
            low = dep_context(fpath, text).lower()
            for rx, label in EXCLUSIVE.items():
                if re.search(rx, low):
                    hits.append((fpath, label, rx))
    return hits


def allowed(label, declared):
    """Is this exclusive label permitted given the product's declared tokens?"""
    lab = label.lower()
    for tok in declared:
        # e.g. declared 'px4_msgs' allows label 'px4_msgs'; 'mavlink' allows 'MAVLink'
        if tok in lab or lab.split()[0] in tok:
            return True
    return False


def main():
    errors = []

    common = os.path.join(PLATFORM_ROOT, "ca55", "app", "common")
    if os.path.isdir(common):
        for fpath, label, _ in scan_dir(common):
            errors.append(f"ca55/app/common references product-exclusive '{label}': "
                          f"{os.path.relpath(fpath, PLATFORM_ROOT)}")

    products_dir = os.path.join(PLATFORM_ROOT, "ca55", "app", "products")
    if os.path.isdir(products_dir):
        for product in sorted(os.listdir(products_dir)):
            pbase = os.path.join(products_dir, product)
            if not os.path.isdir(pbase):
                continue
            declared = declared_tokens_for(product)
            for fpath, label, _ in scan_dir(pbase):
                if not allowed(label, declared):
                    errors.append(
                        f"ca55/app/products/{product} references UNDECLARED product dep '{label}': "
                        f"{os.path.relpath(fpath, PLATFORM_ROOT)} "
                        f"(declare it in products/{product}.yaml)")

    if errors:
        print("check-ros-product-deps: FAIL", file=sys.stderr)
        for e in errors:
            print(f"  - {e}", file=sys.stderr)
        return 1
    print("check-ros-product-deps: OK (common clean; product deps declared)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
