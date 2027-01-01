#!/usr/bin/env bash
# rzv2h-platform unified build entrypoint.
#
# Phase 1 scope: `--component ros` only (parse products/<p>.yaml, resolve ros_base_paths +
# external_ros, run the duplicate-package guard, invoke colcon). `agent`, `model`, `all`,
# deploy, and systemd rendering are added in Phase 7/8.
#
# Usage:
#   tools/build.sh --product {drone|wl} --component {ros|agent|model|all} [--product-root DIR] [--ros-out DIR]
#
# Root resolution (locked):
#   PLATFORM_ROOT = dirname(dirname(realpath(this script)))   # -> <repo>/<submodule-parent>/rzv2h-platform OR standalone
#   if PLATFORM_ROOT looks like <X>/{src,platform}/rzv2h-platform:  PRODUCT_ROOT = <X>
#     (submodule path is product-defined: current repos use src/renesas-robotics-platform; platform/ also accepted)
#   else (standalone platform checkout): PRODUCT_ROOT must be passed via --product-root for
#   any component that needs product deps; otherwise fail-fast.
set -euo pipefail

usage() {
  echo "usage: tools/build.sh --product {drone|wl} --component {ros|agent|model|all} [--product-root DIR] [--ros-out DIR]" >&2
  exit 2
}

PRODUCT="" COMPONENT="" PRODUCT_ROOT_ARG="" ROS_OUT_ARG=""
while [ $# -gt 0 ]; do
  case "$1" in
    --product)      PRODUCT="${2:-}"; shift 2;;
    --component)    COMPONENT="${2:-}"; shift 2;;
    --product-root) PRODUCT_ROOT_ARG="${2:-}"; shift 2;;
    # Deterministic colcon output base for deploy/SD provisioning: writes
    # <dir>/{build,install,log} with --merge-install. Omitted → colcon's CWD defaults (dry runs/CI).
    --ros-out)      ROS_OUT_ARG="${2:-}"; shift 2;;
    -h|--help)      usage;;
    *) echo "unknown arg: $1" >&2; usage;;
  esac
done
[ -n "$PRODUCT" ] && [ -n "$COMPONENT" ] || usage

SELF="$(realpath "${BASH_SOURCE[0]}")"
PLATFORM_ROOT="$(dirname "$(dirname "$SELF")")"

SUBMODULE_PARENT="$(basename "$(dirname "$PLATFORM_ROOT")")"
if [ -n "$PRODUCT_ROOT_ARG" ]; then
  PRODUCT_ROOT="$(realpath "$PRODUCT_ROOT_ARG")"
elif [ "$(basename "$PLATFORM_ROOT")" = "rzv2h-platform" ] && \
     { [ "$SUBMODULE_PARENT" = "src" ] || [ "$SUBMODULE_PARENT" = "platform" ]; }; then
  # submodule path is product-defined: current repos use src/renesas-robotics-platform; platform/ also accepted.
  PRODUCT_ROOT="$(dirname "$(dirname "$PLATFORM_ROOT")")"
else
  PRODUCT_ROOT=""   # standalone checkout; required for product components
fi
export PLATFORM_ROOT PRODUCT_ROOT

YAML="$PLATFORM_ROOT/products/${PRODUCT}.yaml"
[ -f "$YAML" ] || { echo "no product yaml: $YAML" >&2; exit 1; }

# Pull ros_base_paths out of the product yaml (PyYAML — single source of truth).
mapfile -t RAW_BASES < <(python3 - "$YAML" <<'PY'
import sys, yaml
doc = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
for p in (doc.get("ros_base_paths") or []):
    print(p)
PY
)

# external_ros packages (e.g. px4_msgs) are colcon inputs too — their source/import paths must be
# on the base-path set so PX4-dependent packages can find them. Resolving these can
# require PRODUCT_ROOT; resolve_base() fail-fasts if it's missing.
mapfile -t RAW_EXT < <(python3 - "$YAML" <<'PY'
import sys, yaml
doc = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
for p in ((doc.get("external_ros") or {}).get("packages") or []):
    if p.get("path"):
        print(p["path"])
PY
)

# external_source_roots → CMake cache vars (e.g. WL_APP_ROOT) for product packages that compile
# product-owned source from the product repo (wl_sil_node). Emitted as KEY=VALUE lines.
mapfile -t RAW_SRC_ROOTS < <(python3 - "$YAML" <<'PY'
import sys, yaml
doc = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
for k, v in (doc.get("external_source_roots") or {}).items():
    print(f"{k}={v}")
PY
)

resolve_base() {
  local b="$1"
  if printf '%s' "$b" | grep -q '\${PRODUCT_ROOT}'; then
    if [ -z "$PRODUCT_ROOT" ]; then
      echo "FATAL: ros_base_path needs PRODUCT_ROOT (pass --product-root): $b" >&2
      exit 1
    fi
    b="${b//\$\{PRODUCT_ROOT\}/$PRODUCT_ROOT}"
  fi
  b="${b//\$\{PLATFORM_ROOT\}/$PLATFORM_ROOT}"
  case "$b" in /*) ;; *) b="$PLATFORM_ROOT/$b";; esac   # relative → platform-rooted
  printf '%s' "$b"
}

build_ros() {
  local bases=()
  for raw in "${RAW_BASES[@]}"; do
    bases+=("$(resolve_base "$raw")")
  done
  if [ "${#RAW_EXT[@]}" -gt 0 ]; then
    for raw in "${RAW_EXT[@]}"; do
      bases+=("$(resolve_base "$raw")")   # external_ros package paths (e.g. px4_msgs)
    done
  fi
  # external_source_roots → -D cache vars (resolve ${PRODUCT_ROOT}/${PLATFORM_ROOT}); fail-fast if a
  # value needs PRODUCT_ROOT and it's missing (matches resolve_base semantics).
  local cmake_args=()
  if [ "${#RAW_SRC_ROOTS[@]}" -gt 0 ]; then
    for kv in "${RAW_SRC_ROOTS[@]}"; do
      local key="${kv%%=*}" val="${kv#*=}"
      if printf '%s' "$val" | grep -q '\${PRODUCT_ROOT}'; then
        [ -n "$PRODUCT_ROOT" ] || { echo "FATAL: external_source_roots.$key needs PRODUCT_ROOT (pass --product-root)" >&2; exit 1; }
        val="${val//\$\{PRODUCT_ROOT\}/$PRODUCT_ROOT}"
      fi
      val="${val//\$\{PLATFORM_ROOT\}/$PLATFORM_ROOT}"
      cmake_args+=("-D${key}=${val}")
    done
  fi

  # --ros-out → deterministic merge-install tree for deploy/SD provisioning. The product
  # wrapper points board deploy at <dir>/install; no flags → colcon CWD defaults (dry runs/CI).
  local out_flags=()
  local global_flags=()   # colcon GLOBAL options — MUST precede the `build` verb
  if [ -n "$ROS_OUT_ARG" ]; then
    local ros_out; ros_out="$(realpath -m "$ROS_OUT_ARG")"
    mkdir -p "$ros_out"
    out_flags+=(--build-base "$ros_out/build" --install-base "$ros_out/install" --merge-install)
    # --log-base is a colcon GLOBAL option: `colcon --log-base X build ...`. Newer
    # colcon-core (>=0.19) rejects it AFTER the `build` verb ("unrecognized arguments:
    # --log-base"); older colcon tolerated it — which is why this only broke on the
    # newer OS. Keep it in the global slot (before `build`), not in out_flags.
    global_flags+=(--log-base "$ros_out/log")
  fi

  echo "[build.sh] product=$PRODUCT  PLATFORM_ROOT=$PLATFORM_ROOT  PRODUCT_ROOT=${PRODUCT_ROOT:-<none>}"
  "$PLATFORM_ROOT/tools/check-colcon-base-paths.py" "${bases[@]}"
  local cmake_msg=""
  [ "${#cmake_args[@]}" -gt 0 ] && cmake_msg=" --cmake-args ${cmake_args[*]}"
  echo "[build.sh] colcon ${global_flags[*]} build --base-paths ${bases[*]} ${out_flags[*]} --packages-up-to rzv2h_bringup_${PRODUCT}${cmake_msg}"
  if command -v colcon >/dev/null 2>&1; then
    if [ "${#cmake_args[@]}" -gt 0 ]; then
      colcon "${global_flags[@]}" build --base-paths "${bases[@]}" "${out_flags[@]}" --packages-up-to "rzv2h_bringup_${PRODUCT}" --cmake-args "${cmake_args[@]}"
    else
      colcon "${global_flags[@]}" build --base-paths "${bases[@]}" "${out_flags[@]}" --packages-up-to "rzv2h_bringup_${PRODUCT}"
    fi
  else
    echo "[build.sh] colcon not in PATH — command printed only (dry run)." >&2
  fi
}

build_agent() {
  [ -n "$PRODUCT_ROOT" ] || { echo "[build.sh] FATAL: --component agent needs --product-root (the consuming product repo)" >&2; exit 1; }
  # Resolve the products/<p>.yaml agent: block (+ top-level toolchain) into env for build_agent_core.sh.
  # shlex-quoted exports → safe to eval (our own trusted emitter).
  eval "$(python3 - "$YAML" "$PLATFORM_ROOT" "$PRODUCT_ROOT" <<'PY'
import sys, yaml, shlex
ypath, plat, prod = sys.argv[1], sys.argv[2], sys.argv[3]
doc = yaml.safe_load(open(ypath, encoding="utf-8")) or {}
ag = doc.get("agent") or {}
def rz(s): return str(s).replace("${PLATFORM_ROOT}", plat).replace("${PRODUCT_ROOT}", prod)
def ex(k, v): print(f"export {k}={shlex.quote(v)}")
ex("POKY_ENV", str(doc.get("toolchain", "")))
ex("AGENT_CROSS", rz(ag.get("cmake_toolchain_file", "")))
ex("AGENT_BUILD_DIR", rz(ag.get("build_dir", "")))
ex("AGENT_MICRO_XRCE_BUILD_DIR", rz(ag.get("micro_xrce_build_dir", "")))
ex("PIN_MODE", str(doc.get("pin_mode", "staged")))  # single source: top-level pin_mode
ex("AGENT_FORBIDDEN_REGEX", str(ag.get("forbidden_compile_paths", "")))
ex("AGENT_CMAKE_ARGS", "\n".join(rz(a) for a in (ag.get("cmake_args") or [])))
ex("AGENT_RSCTBL_HEADERS", "\n".join(rz(h) for h in (ag.get("rsc_table_headers") or [])))
PY
)"
  [ -n "${AGENT_CROSS:-}" ] || { echo "[build.sh] FATAL: products/${PRODUCT}.yaml has no agent: block" >&2; exit 1; }
  export RZV2H_PRODUCT="$PRODUCT" PRODUCT_ROOT RZV2H_PLATFORM_DIR="$PLATFORM_ROOT"
  echo "[build.sh] agent build: product=$PRODUCT  build_dir=$AGENT_BUILD_DIR  (deploy stays in the product wrapper)"
  bash "$PLATFORM_ROOT/ca55/agent/scripts/build_agent_core.sh"
}

build_model() {
  # Validate the product's declared model_locks (offline: schema + target/runtime + non-zero sha; no
  # download). Full fetch+verify+patch is the integration/release lane (needs the artifact store).
  mapfile -t LOCKS < <(python3 - "$YAML" <<'PY'
import sys, yaml
doc = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
for _role, p in (doc.get("model_locks") or {}).items():
    print(p)
PY
)
  if [ "${#LOCKS[@]}" -eq 0 ]; then
    echo "[build.sh] product $PRODUCT declares no model_locks — nothing to validate."
    return 0
  fi
  local lk
  for lk in "${LOCKS[@]}"; do
    local lp="$lk"; case "$lp" in /*) ;; *) lp="$PLATFORM_ROOT/$lp";; esac
    echo "[build.sh] validate model lock: $lk"
    python3 "$PLATFORM_ROOT/tools/drpai/fetch_model.py" validate-lock --offline --lock "$lp"
  done
}

case "$COMPONENT" in
  ros)   build_ros;;
  agent) build_agent;;
  model) build_model;;
  all)   build_ros; build_agent; build_model;;
  *)     usage;;
esac
