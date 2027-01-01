#!/usr/bin/env python3
"""Validate products/<product>.yaml against the locked schema.

Two modes:
  --mode schema     Structure only. No private paths/secrets/downloads. Runs in platform CI.
  --mode resolved   Expands ${PLATFORM_ROOT}/${PRODUCT_ROOT} and checks that referenced
                    .repos manifests, import paths, vendor roots, and source roots exist.
                    Requires --product-root. Runs in the product repo integration lane.

Locked policies enforced here:
  * external_ros.manifest is REQUIRED iff external_ros.packages is non-empty
    (an empty manifest is not a valid stand-in).
  * pin_mode in {staged, committed}.
  * external_ros.packages[] entries need {package, path}; external_non_ros.vendor_includes[]
    need {name, root}.
  * model_locks is a (possibly empty) map of role -> lock path.
"""
import argparse
import re
import os
import sys

try:
    import yaml
except ImportError:
    sys.stderr.write("check-product-yaml: PyYAML required (pip install pyyaml)\n")
    sys.exit(2)

REQUIRED_KEYS = [
    "target", "ros_base_paths", "external_ros", "external_non_ros",
    "external_source_roots", "pin_mode", "toolchain",
    "systemd_templates", "deploy_services", "model_locks", "hooks",
]
PIN_MODES = {"staged", "committed"}


def err(errors, msg):
    errors.append(msg)


def check_schema(doc, errors):
    if not isinstance(doc, dict):
        err(errors, "top-level document is not a mapping")
        return
    for k in REQUIRED_KEYS:
        if k not in doc:
            err(errors, f"missing required key: {k}")

    if not isinstance(doc.get("target", ""), str) or not doc.get("target"):
        err(errors, "target must be a non-empty string")

    if not isinstance(doc.get("ros_base_paths"), list) or not doc.get("ros_base_paths"):
        err(errors, "ros_base_paths must be a non-empty list")

    ext = doc.get("external_ros")
    valid_sources = {"vendored", "manifest"}
    if not isinstance(ext, dict):
        err(errors, "external_ros must be a mapping")
    else:
        pkgs = ext.get("packages")
        manifest_needed = False
        if not isinstance(pkgs, list):
            err(errors, "external_ros.packages must be a list")
        else:
            for i, p in enumerate(pkgs):
                if not isinstance(p, dict) or "package" not in p or "path" not in p:
                    err(errors, f"external_ros.packages[{i}] needs {{package, path}}")
                    continue
                src = p.get("source", "manifest")
                if src not in valid_sources:
                    err(errors, f"external_ros.packages[{i}].source must be one of {sorted(valid_sources)}")
                if src == "manifest":
                    manifest_needed = True
            # A manifest (.repos) is the source of repo+version ONLY for packages that are
            # vcs-imported (source: manifest). Vendored-in-tree packages need no manifest.
            if manifest_needed and not ext.get("manifest"):
                err(errors, "external_ros.manifest is required when a package has source: manifest")
            if not manifest_needed and ext.get("manifest"):
                err(errors, "external_ros.manifest must be omitted when no package uses source: manifest")

    enr = doc.get("external_non_ros")
    if enr is not None:
        if not isinstance(enr, dict):
            err(errors, "external_non_ros must be a mapping")
        else:
            vi = enr.get("vendor_includes", [])
            if not isinstance(vi, list):
                err(errors, "external_non_ros.vendor_includes must be a list")
            else:
                for i, v in enumerate(vi):
                    if not isinstance(v, dict) or "name" not in v or "root" not in v:
                        err(errors, f"external_non_ros.vendor_includes[{i}] needs {{name, root}}")

    if not isinstance(doc.get("external_source_roots", {}), dict):
        err(errors, "external_source_roots must be a mapping")

    if doc.get("pin_mode") not in PIN_MODES:
        err(errors, f"pin_mode must be one of {sorted(PIN_MODES)}")

    for k in ("systemd_templates", "deploy_services"):
        if not isinstance(doc.get(k), list):
            err(errors, f"{k} must be a list")

    if not isinstance(doc.get("model_locks", {}), dict):
        err(errors, "model_locks must be a mapping (role -> lock path)")

    if not isinstance(doc.get("hooks", {}), dict):
        err(errors, "hooks must be a mapping")

    # agent: block is optional; validate structure when present.
    ag = doc.get("agent")
    if ag is not None:
        if not isinstance(ag, dict):
            err(errors, "agent must be a mapping")
        else:
            for k in ("cmake_toolchain_file", "build_dir", "micro_xrce_build_dir"):
                if not isinstance(ag.get(k), str) or not ag.get(k):
                    err(errors, f"agent.{k} must be a non-empty string")
            # pin_mode is the single top-level field; agent.pin_mode is redundant. Allow it only if
            # it equals the top-level value (no second source of truth).
            if "pin_mode" in ag and ag.get("pin_mode") != doc.get("pin_mode"):
                err(errors, "agent.pin_mode duplicates top-level pin_mode and must match it (or be omitted)")
            if not isinstance(ag.get("cmake_args", []), list):
                err(errors, "agent.cmake_args must be a list of KEY=VAL strings")
            else:
                for i, a in enumerate(ag.get("cmake_args", [])):
                    if not isinstance(a, str) or "=" not in a:
                        err(errors, f"agent.cmake_args[{i}] must be 'KEY=VAL'")
            # Critical guard inputs must be present (schema must not allow silently disabling the
            # rsc_table ABI guard or the quarantine guard). The list MAY be empty: after layout
            # Phase E the platform canonicals (cr8/openamp + ca55/agent/core rsc_table.h) are
            # always checked by the gate; entries here are EXTRA product-local copies only
            # (WL keeps none since E2b; drone keeps its legacy board/ca55/agent copy).
            rth = ag.get("rsc_table_headers")
            if not isinstance(rth, list):
                err(errors, "agent.rsc_table_headers must be a list (extra product-local rsc_table.h "
                            "copies; may be empty — platform canonicals are always checked)")
            if not isinstance(ag.get("forbidden_compile_paths"), str) or not ag.get("forbidden_compile_paths"):
                err(errors, "agent.forbidden_compile_paths must be a non-empty string ERE (the quarantine guard requires it)")
            # v2 (optional): agent.plugins — declared agent feature modules (e.g. px4_rpc, mavlink,
            # qgc_stream, drpai_camera). The core/plugin split (#4) consumes this; until then it is
            # advisory. List of non-empty strings when present.
            if "plugins" in ag:
                pl = ag.get("plugins")
                if not isinstance(pl, list) or any(not isinstance(x, str) or not x for x in pl):
                    err(errors, "agent.plugins must be a list of non-empty strings")

    check_schema_v2_optional(doc, errors)
    check_deploy_optional(doc, errors)


# ── Schema v2 (additive, ALL optional) ────────────────────────────────────────────────────────────
# The robot contract that lets a non-drone/WL product (6-DOF arm, dexterous hand) declare its shape
# WITHOUT encoding it in CMake args. None of these are required — current drone/WL yamls omit them and
# still pass. As products adopt them, individual fields can be promoted to required per target/morphology.
#   capabilities       list[str]  — capability bundles the product selects (drives bringup; see #2 catalog)
#   robot              mapping    — morphology descriptor (e.g. morphology, dof, base, end_effector)
#   control_interfaces list       — command surfaces the product exposes (trajectory_setpoint, cmd_vel,
#                                    joint_trajectory, gripper_command, ...)
#   sensors / actuators list      — declared sensor/actuator inventory (imu, force_torque, tactile, joints)
#   safety             mapping    — limits the safety guard verifies (joint_limits, torque_caps,
#                                    collision_zones, estop_mode, gripper_pinch_limit)
#   frames             mapping    — TF frame roots (base_frame, odom_frame, tool_frame)
V2_LIST_FIELDS = ("capabilities", "control_interfaces", "sensors", "actuators")
V2_MAP_FIELDS = ("robot", "safety", "frames")


def check_schema_v2_optional(doc, errors):
    for k in V2_LIST_FIELDS:
        if k in doc and not isinstance(doc.get(k), list):
            err(errors, f"{k} must be a list when present (schema v2, optional)")
    # capabilities entries must be non-empty strings (bundle names)
    if isinstance(doc.get("capabilities"), list):
        for i, c in enumerate(doc["capabilities"]):
            if not isinstance(c, str) or not c:
                err(errors, f"capabilities[{i}] must be a non-empty string (a capability bundle name)")
    for k in V2_MAP_FIELDS:
        if k in doc and not isinstance(doc.get(k), dict):
            err(errors, f"{k} must be a mapping when present (schema v2, optional)")


DEPLOY_SAFE_ARGV = re.compile(r'^[A-Za-z0-9_@%+=:,./-]+$')
DEPLOY_SAFE_FWD = re.compile(
    r'^(argv:--[a-z][a-z0-9-]*|env:[A-Z][A-Z0-9_]*(=[A-Za-z0-9_./:-]+)?)$')


def check_deploy_optional(doc, errors):
    """PR-U1 `deploy:` schema — STRICTLY DECLARATIVE (no free-form shell anywhere).
    deploy.agent {binary_dest, libs_dest, service, delegate[argv], forward{},
    closure_manifest?} required when deploy: present; deploy.cr8 OPTIONAL per
    product (absent => deploy_board fails closed on cr8/all)."""
    dep = doc.get("deploy")
    if dep is None:
        return
    if not isinstance(dep, dict):
        err(errors, "deploy must be a mapping when present")
        return

    DENY_RE = re.compile(r"^(sh|bash|dash|zsh|ksh|csh|fish|env|python[0-9.]*|"
                         r"perl[0-9.]*|ruby[0-9.]*|node|nodejs|eval|exec|xargs|busybox)$")

    def chk_delegate(name, node):
        d = node.get("delegate")
        if not (isinstance(d, list) and d and
                all(isinstance(x, str) and DEPLOY_SAFE_ARGV.match(x) for x in d)):
            err(errors, f"deploy.{name}.delegate must be a non-empty argv list of "
                        f"safe tokens (no shell metacharacters — declarative-only)")
        elif DENY_RE.match(os.path.basename(d[0])):
            err(errors, f"deploy.{name}.delegate[0]='{d[0]}' is a shell/interpreter — "
                        f"named product scripts only (no [\"sh\",\"-c\",...])")
        fwd = node.get("forward", {})
        if not isinstance(fwd, dict):
            err(errors, f"deploy.{name}.forward must be a mapping")
            return
        for k, v in fwd.items():
            if not (isinstance(v, str) and DEPLOY_SAFE_FWD.match(v)):
                err(errors, f"deploy.{name}.forward.{k}: '{v}' must be "
                            f"argv:--flag or env:VAR[=fixed]")

    agent = dep.get("agent")
    if not isinstance(agent, dict):
        err(errors, "deploy.agent is required when deploy: is present")
        return
    for k in ("binary_dest", "libs_dest"):
        v = agent.get(k)
        if not (isinstance(v, str) and v.startswith("/")):
            err(errors, f"deploy.agent.{k} must be an absolute path")
    if not (isinstance(agent.get("service"), str) and agent.get("service")):
        err(errors, "deploy.agent.service must be a non-empty unit name")
    chk_delegate("agent", agent)
    cm = agent.get("closure_manifest")
    if cm is not None:
        if not (isinstance(cm, str) and DEPLOY_SAFE_ARGV.match(cm)):
            err(errors, "deploy.agent.closure_manifest must be a safe relative path")
        elif cm.startswith("/") or ".." in cm.split("/"):
            err(errors, "deploy.agent.closure_manifest must be product-relative (no absolute, no '..')")
    bs = agent.get("binary_src")
    if bs is not None and (not isinstance(bs, str) or bs.startswith("/") or ".." in bs.split("/")):
        err(errors, "deploy.agent.binary_src must be a product-relative path (no absolute, no '..')")
    if "live_bind_dirs" in agent:
        err(errors, "deploy.agent.live_bind_dirs is RETIRED: the verifier "
                    "proves the exact payload by re-running the delegate stage contract — remove the field")
    cr8 = dep.get("cr8")
    if cr8 is not None:
        if not isinstance(cr8, dict):
            err(errors, "deploy.cr8 must be a mapping when present")
        else:
            chk_delegate("cr8", cr8)


def expand(val, platform_root, product_root, errors, where):
    s = val
    if "${PLATFORM_ROOT}" in s:
        s = s.replace("${PLATFORM_ROOT}", platform_root)
    if "${PRODUCT_ROOT}" in s:
        if not product_root:
            err(errors, f"{where}: needs PRODUCT_ROOT (pass --product-root)")
            return None
        s = s.replace("${PRODUCT_ROOT}", product_root)
    return s


def check_resolved(doc, platform_root, product_root, errors):
    ext = doc.get("external_ros", {}) or {}
    pkgs = ext.get("packages") or []
    manifest = ext.get("manifest")
    manifest_text = None
    if manifest:
        mpath = expand(manifest, platform_root, product_root, errors, "external_ros.manifest")
        if mpath:
            if not os.path.isfile(mpath):
                err(errors, f"external_ros.manifest not found: {mpath}")
            else:
                manifest_text = open(mpath, encoding="utf-8").read()
    for p in pkgs:
        ipath = expand(p.get("path", ""), platform_root, product_root, errors,
                       f"external_ros.packages[{p.get('package')}].path")
        if ipath and not os.path.exists(ipath):
            err(errors, f"package source/import path missing: {ipath}")
        if p.get("source", "manifest") == "manifest":
            if manifest_text is None:
                err(errors, f"package '{p.get('package')}' is source: manifest but no manifest is set")
            # NOTE: substring check only. When a real source: manifest dep is
            # introduced, parse the vcstool .repos YAML structurally (verify the repo entry AND
            # that `path` matches its import dir) instead of this text scan.
            elif p.get("package") and p["package"] not in manifest_text:
                err(errors, f"package '{p['package']}' not present in manifest")

    for v in (doc.get("external_non_ros", {}) or {}).get("vendor_includes", []) or []:
        root = expand(v.get("root", ""), platform_root, product_root, errors,
                      f"vendor_includes[{v.get('name')}].root")
        if root and not os.path.exists(root):
            err(errors, f"vendor_include root missing: {root}")

    for key, val in (doc.get("external_source_roots", {}) or {}).items():
        rp = expand(val, platform_root, product_root, errors, f"external_source_roots.{key}")
        if rp and not os.path.exists(rp):
            err(errors, f"external_source_roots.{key} missing: {rp}")

    # model_locks: each referenced lock (platform-relative) must exist.
    for role, lockrel in (doc.get("model_locks", {}) or {}).items():
        lp = expand(lockrel, platform_root, product_root, errors, f"model_locks.{role}")
        if lp:
            cand = lp if os.path.isabs(lp) else os.path.join(platform_root, lp)
            if not os.path.isfile(cand):
                err(errors, f"model_locks.{role} lock missing: {cand}")

    # agent inputs that must exist (resolved): toolchain file + rsc_table headers. build_dir /
    # micro_xrce_build_dir are OUTPUT dirs (not checked). cmake_args path values vary, skipped.
    ag = doc.get("agent")
    if isinstance(ag, dict):
        tcf = expand(ag.get("cmake_toolchain_file", ""), platform_root, product_root, errors,
                     "agent.cmake_toolchain_file")
        if tcf and not os.path.isfile(tcf):
            err(errors, f"agent.cmake_toolchain_file missing: {tcf}")
        for h in ag.get("rsc_table_headers", []) or []:
            hp = expand(h, platform_root, product_root, errors, "agent.rsc_table_headers[]")
            if hp and not os.path.isfile(hp):
                err(errors, f"agent.rsc_table_headers entry missing: {hp}")

    for rb in doc.get("ros_base_paths", []) or []:
        rp = expand(rb, platform_root, product_root, errors, "ros_base_paths[]")
        if rp:
            cand = rp if os.path.isabs(rp) else os.path.join(platform_root, rp)
            if not os.path.exists(cand):
                err(errors, f"ros_base_path missing: {cand}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("yaml_files", nargs="+")
    ap.add_argument("--mode", choices=["schema", "resolved"], default="schema")
    ap.add_argument("--product-root", default=os.environ.get("PRODUCT_ROOT", ""))
    ap.add_argument("--platform-root",
                    default=os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
    a = ap.parse_args()

    if a.mode == "resolved" and not a.product_root:
        sys.stderr.write("check-product-yaml --mode resolved requires --product-root\n")
        return 2

    rc = 0
    for f in a.yaml_files:
        errors = []
        try:
            doc = yaml.safe_load(open(f, encoding="utf-8"))
        except yaml.YAMLError as e:
            print(f"{f}: INVALID YAML: {e}", file=sys.stderr)
            rc = 1
            continue
        check_schema(doc, errors)
        if a.mode == "resolved" and not errors:
            check_resolved(doc, os.path.realpath(a.platform_root),
                           os.path.realpath(a.product_root) if a.product_root else "", errors)
        if errors:
            rc = 1
            print(f"{f}: FAIL ({a.mode})", file=sys.stderr)
            for e in errors:
                print(f"  - {e}", file=sys.stderr)
        else:
            print(f"{f}: OK ({a.mode})")
    return rc


if __name__ == "__main__":
    sys.exit(main())
