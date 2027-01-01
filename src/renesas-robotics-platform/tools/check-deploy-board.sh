#!/usr/bin/env bash
# PR-U1 gate suite for tools/deploy_board.{sh,py} (plan rev4 §5). Fail-closed.
# Covers: schema positive/negative, dry-run goldens (drone+WL), WL cr8/all
# fail-closed, pack non-zero, default-host refusal, closure-manifest
# verify-BEFORE-mutation (tamper => refuse, rc=5, delegate NOT invoked).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(dirname "$HERE")"
GOLD="$HERE/deploy-goldens"
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
PASS=0; FAIL=0
ok()  { echo "  PASS: $1"; PASS=$((PASS+1)); }
bad() { echo "  FAIL: $1"; FAIL=$((FAIL+1)); }

run() { # run <expected_rc> <outfile> -- args...
  local want="$1" out="$2"; shift 2; shift # consume --
  local rc=0
  python3 "$HERE/deploy_board.py" "$@" >"$out" 2>&1 || rc=$?
  [ "$rc" = "$want" ]
}

echo "[1] schema: real product yamls must pass"
python3 "$HERE/check-product-yaml.py" "$ROOT/products/drone.yaml" "$ROOT/products/wl.yaml" --mode schema >/dev/null \
  && ok "drone+wl schema" || bad "drone+wl schema"

echo "[2] schema negatives"
cat > "$TMP/bad1.yaml" << 'EOF'
target: t
ros_base_paths: [x]
external_ros: {packages: []}
external_non_ros: {}
external_source_roots: {}
pin_mode: committed
toolchain: /t
systemd_templates: []
deploy_services: []
model_locks: {}
hooks: {}
deploy:
  agent:
    binary_dest: /usr/bin/X
    libs_dest: /home/root/libs
    service: x.service
    delegate: ["sh", "-c", "rm -rf / ; echo pwned"]
EOF
if python3 "$HERE/check-product-yaml.py" "$TMP/bad1.yaml" --mode schema >/dev/null 2>&1; then
  bad "shell-metachar delegate ACCEPTED (must reject)"
else ok "shell-metachar delegate rejected"; fi
sed 's/^    service: x.service$//' "$TMP/bad1.yaml" | sed 's|delegate: .*|delegate: ["ok.sh"]|' > "$TMP/bad2.yaml"
if python3 "$HERE/check-product-yaml.py" "$TMP/bad2.yaml" --mode schema >/dev/null 2>&1; then
  bad "missing deploy.agent.service ACCEPTED"; else ok "missing service rejected"; fi

echo "[3] dry-run goldens (TEST-NET host 192.0.2.1, product-root placeholder)"
mkdir -p "$GOLD"
declare -A CASES=(
  [drone_ca55]="--product drone --product-root /PRODUCT_ROOT --host 192.0.2.1 --dry-run ca55"
  [drone_cr8]="--product drone --product-root /PRODUCT_ROOT --host 192.0.2.1 --dry-run cr8"
  [drone_all]="--product drone --product-root /PRODUCT_ROOT --host 192.0.2.1 --dry-run all"
  [wl_ca55]="--product wl --product-root /PRODUCT_ROOT --host 192.0.2.1 --dry-run ca55"
  [wl_cr8]="--product wl --product-root /PRODUCT_ROOT --host 192.0.2.1 --dry-run cr8"
  [wl_all]="--product wl --product-root /PRODUCT_ROOT --host 192.0.2.1 --dry-run all"
)
for c in drone_ca55 drone_cr8 drone_all wl_ca55 wl_cr8 wl_all; do
  # shellcheck disable=SC2086
  if run 0 "$TMP/$c.out" -- ${CASES[$c]}; then
    if [ -f "$GOLD/$c.txt" ]; then
      diff -u "$GOLD/$c.txt" "$TMP/$c.out" >/dev/null && ok "golden $c" || { bad "golden $c DIFFERS"; diff -u "$GOLD/$c.txt" "$TMP/$c.out" | head -10; }
    else cp "$TMP/$c.out" "$GOLD/$c.txt"; ok "golden $c CREATED (first run)"; fi
  else bad "dry-run $c rc!=0"; cat "$TMP/$c.out" | head -5; fi
done

echo "[4] no-cr8 product fail-closed (rc=3, clear message) — fixture platform root"
# WL gained deploy.cr8 (stamp-gated compile.sh deploy-cr8), so the fail-closed
# path is covered by a FIXTURE product yaml without cr8, run through a copied
# deploy_board.py (platform_root is script-relative).
FIXP="$TMP/plat"; mkdir -p "$FIXP/tools" "$FIXP/products"
cp "$HERE/deploy_board.py" "$FIXP/tools/"
python3 - "$ROOT/products/wl.yaml" "$FIXP/products/nocr8.yaml" <<'EOPY'
import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))
d['deploy'].pop('cr8', None)
yaml.safe_dump(d, open(sys.argv[2], 'w'))
EOPY
run_fix() { local want=$1 out=$2; shift 2; local rc=0
  python3 "$FIXP/tools/deploy_board.py" "$@" >"$out" 2>&1 || rc=$?
  [ "$rc" -eq "$want" ]; }
for m in cr8 all; do
  if run_fix 3 "$TMP/nocr8_$m.out" --product nocr8 --product-root /PRODUCT_ROOT --host 192.0.2.1 --dry-run $m \
     && grep -q "no stamp-verified CR8 delegate" "$TMP/nocr8_$m.out"; then
    ok "nocr8 $m fail-closed"; else bad "nocr8 $m did not fail closed"; cat "$TMP/nocr8_$m.out" | head -3; fi
done

echo "[5] pack not implemented in U1 (rc=2)"
if run 2 "$TMP/pack.out" -- --product drone --product-root /PRODUCT_ROOT pack \
   && grep -q "not implemented in U1" "$TMP/pack.out"; then ok "pack rc=2"; else bad "pack"; fi

echo "[6] default-host refusal (no --host on a host-forwarding delegate, rc=4)"
if run 4 "$TMP/nohost.out" -- --product drone --product-root /PRODUCT_ROOT --dry-run cr8 \
   && grep -q "refusing a default-host deploy" "$TMP/nohost.out"; then
  ok "no-host refused (cr8)"; else bad "no-host NOT refused (cr8)"; cat "$TMP/nohost.out" | head -3; fi
# refusal phải đứng TRƯỚC closure verify/stage trên ca55/all (LIVE mode,
# fake root /PRODUCT_ROOT — nếu verify chạy trước sẽ rc=5 manifest-missing thay vì rc=4)
for m in ca55 all; do
  if run 4 "$TMP/nohost_$m.out" -- --product drone --product-root /PRODUCT_ROOT $m \
     && grep -q "refusing a default-host deploy" "$TMP/nohost_$m.out" \
     && ! grep -q "manifest" "$TMP/nohost_$m.out"; then
    ok "no-host refused ($m) BEFORE closure verify"; else bad "no-host $m wrong order"; cat "$TMP/nohost_$m.out" | head -3; fi
done

echo "[7] closure manifest verify-BEFORE-mutation (tamper => rc=5, delegate not run)"
FR="$TMP/fakeroot"; mkdir -p "$FR/board/ca55/agent"
echo "real-bytes" > "$FR/board/ca55/agent/CustomXRCEAgent"
( cd "$FR/board/ca55/agent" && sha256sum CustomXRCEAgent > agent_closure.SHA256SUMS )
echo "TAMPERED" >> "$FR/board/ca55/agent/CustomXRCEAgent"
cat > "$FR/board/ca55/deploy_ca55.sh" << 'EOS'
#!/bin/sh
echo "DELEGATE EXECUTED — MUST NOT HAPPEN" > delegate_ran.marker
EOS
chmod +x "$FR/board/ca55/deploy_ca55.sh"
if run 5 "$TMP/closure.out" -- --product drone --product-root "$FR" --host 192.0.2.1 ca55 \
   && grep -q "verification FAILED" "$TMP/closure.out" && [ ! -f "$FR/delegate_ran.marker" ]; then
  ok "tampered closure refused BEFORE delegate"; else bad "closure gate"; cat "$TMP/closure.out" | head -4; fi
# missing manifest must also refuse (rc=5)
rm "$FR/board/ca55/agent/agent_closure.SHA256SUMS"
if run 5 "$TMP/closure2.out" -- --product drone --product-root "$FR" --host 192.0.2.1 ca55; then
  ok "missing manifest refused"; else bad "missing manifest accepted"; fi

echo "[7b/7d] EXACT-payload roundtrip trên fake root THEO LAYOUT THẬT (stage = libs-only như do_stage)"
FR3="$TMP/fakeroot3"; MX="$FR3/board/ca55/agent/build_micro_xrce_canonical"
mkdir -p "$FR3/board/ca55/agent/build_platform" "$MX/temp_install/fastdds-3.6.1/lib" "$MX/temp_install/fastcdr-2.2.4/lib"
printf 'agent-binary-bytes' > "$FR3/board/ca55/agent/build_platform/CustomXRCEAgent"
printf 'uxr-agent-lib' > "$MX/libmicroxrcedds_agent.so.1.0"
printf 'fastdds-361' > "$MX/temp_install/fastdds-3.6.1/lib/libfastdds.so.3.6.1.0"
printf 'fastcdr-224' > "$MX/temp_install/fastcdr-2.2.4/lib/libfastcdr.so.2.2.4"
cat > "$FR3/board/ca55/deploy_ca55.sh" << 'EOS'
#!/bin/sh
# mirror real do_stage: stage <DESTDIR> ships LIBS ONLY via broad globs (lib*.so*)
case "$1" in
  stage) mkdir -p "$2"
    cp -a board/ca55/agent/build_micro_xrce_canonical/libmicroxrcedds_agent.so* "$2/" 2>/dev/null
    cp -a board/ca55/agent/build_micro_xrce_canonical/temp_install/fastdds-3.6.1/lib/libfastdds.so* "$2/" 2>/dev/null
    cp -a board/ca55/agent/build_micro_xrce_canonical/temp_install/fastcdr-2.2.4/lib/libfastcdr.so* "$2/" 2>/dev/null ;;
  deploy) echo OK > delegate_deploy.marker ;;
esac
EOS
chmod +x "$FR3/board/ca55/deploy_ca55.sh"
# stale file trong closure dir phải bị clean trước khi stamp
mkdir -p "$FR3/board/ca55/agent/agent_closure"; printf 'STALE' > "$FR3/board/ca55/agent/agent_closure/stale_old.so"
if run 0 "$TMP/st3.out" -- --product drone --product-root "$FR3" stage-closure \
   && [ -f "$FR3/board/ca55/agent/agent_closure.SHA256SUMS" ] \
   && ! grep -q stale_old "$FR3/board/ca55/agent/agent_closure.SHA256SUMS" \
   && grep -q CustomXRCEAgent "$FR3/board/ca55/agent/agent_closure.SHA256SUMS"; then
  ok "stage-closure: declared path + fresh dir (stale dropped) + binary_src stamped"
else bad "stage-closure stamping"; cat "$TMP/st3.out" | head -4; fi
if run 0 "$TMP/rt3.out" -- --product drone --product-root "$FR3" --host 192.0.2.1 ca55 \
   && grep -q "EXACT payload proof" "$TMP/rt3.out" && [ -f "$FR3/delegate_deploy.marker" ]; then
  ok "exact-payload roundtrip PASS + delegate ran"
else bad "roundtrip"; cat "$TMP/rt3.out" | head -5; fi
# UNMANIFESTED payload: file MỚI khớp glob delegate xuất hiện sau stamp → rc=5, delegate KHÔNG chạy
printf 'fastdds-3611-NEW' > "$MX/temp_install/fastdds-3.6.1/lib/libfastdds.so.3.6.1.1"
rm -f "$FR3/delegate_deploy.marker"
if run 5 "$TMP/unman.out" -- --product drone --product-root "$FR3" --host 192.0.2.1 ca55 \
   && grep -q "UNMANIFESTED live payload" "$TMP/unman.out" && [ ! -f "$FR3/delegate_deploy.marker" ]; then
  ok "UNMANIFESTED new file refused before delegate"
else bad "unmanifested payload NOT refused"; cat "$TMP/unman.out" | head -4; fi
rm "$MX/temp_install/fastdds-3.6.1/lib/libfastdds.so.3.6.1.1"
# LIB DRIFT: mutate source sau stamp → rc=5
printf 'fastdds-DRIFT' > "$MX/temp_install/fastdds-3.6.1/lib/libfastdds.so.3.6.1.0"
if run 5 "$TMP/d3.out" -- --product drone --product-root "$FR3" --host 192.0.2.1 ca55 \
   && grep -q "drifted since stage-closure" "$TMP/d3.out" && [ ! -f "$FR3/delegate_deploy.marker" ]; then
  ok "lib drift refused before delegate"; else bad "lib drift"; cat "$TMP/d3.out" | head -4; fi
printf 'fastdds-361' > "$MX/temp_install/fastdds-3.6.1/lib/libfastdds.so.3.6.1.0"
# MISSING: nguồn lib biến mất → fresh stage thiếu file → rc=5
rm "$MX/libmicroxrcedds_agent.so.1.0"
if run 5 "$TMP/miss.out" -- --product drone --product-root "$FR3" --host 192.0.2.1 ca55 \
   && grep -q "MISSING from the current delegate payload" "$TMP/miss.out"; then
  ok "missing stamped lib refused"; else bad "missing lib accepted"; cat "$TMP/miss.out" | head -4; fi
printf 'uxr-agent-lib' > "$MX/libmicroxrcedds_agent.so.1.0"
# BINARY drift (binary_src bind, vẫn giữ): mutate binary → rc=5
printf 'DRIFT' >> "$FR3/board/ca55/agent/build_platform/CustomXRCEAgent"
if run 5 "$TMP/bd.out" -- --product drone --product-root "$FR3" --host 192.0.2.1 ca55 \
   && grep -qE "binary_src .* drifted|manifest verification FAILED" "$TMP/bd.out"; then
  ok "binary drift refused"; else bad "binary drift"; cat "$TMP/bd.out" | head -4; fi

echo "[4b] LIVE wl all: fail-closed TRUOC CA55 leg (khong partial mutation)"
FRW="$TMP/fake_wl"; mkdir -p "$FRW/board/ca55/agent/build_platform" "$FRW/board/ca55/agent/build_micro_xrce_canonical/temp_install/lib"
printf 'wl-agent' > "$FRW/board/ca55/agent/build_platform/CustomXRCEAgent"
printf 'lib' > "$FRW/board/ca55/agent/build_micro_xrce_canonical/temp_install/lib/libfastdds.so.3.6.1.0"
cat > "$FRW/board/ca55/deploy_ca55.sh" << 'EOS'
#!/bin/sh
case "$1" in
  stage) mkdir -p "$2"; cp board/ca55/agent/build_platform/CustomXRCEAgent "$2/"; cp board/ca55/agent/build_micro_xrce_canonical/temp_install/lib/libfastdds.so.3.6.1.0 "$2/" ;;
  deploy) echo MUTATED > ca55_mutated.marker ;;
esac
EOS
chmod +x "$FRW/board/ca55/deploy_ca55.sh"
# wl gained deploy.cr8 — the no-cr8 preflight-ordering proof uses the [4] fixture product.
run_fix 0 "$TMP/wlst.out" --product nocr8 --product-root "$FRW" stage-closure || bad "nocr8 stage for 4b"
if run_fix 3 "$TMP/wlall_live.out" --product nocr8 --product-root "$FRW" --host 192.0.2.1 all \
   && grep -q "BEFORE the CA55 leg" "$TMP/wlall_live.out" && [ ! -f "$FRW/ca55_mutated.marker" ]; then
  ok "LIVE nocr8 all refused BEFORE CA55 (no mutation marker)"
else bad "nocr8 all mutated CA55 first"; ls "$FRW/ca55_mutated.marker" 2>/dev/null; cat "$TMP/wlall_live.out" | head -3; fi

echo "[7e] binary_src runtime path-safety"
cat > "$TMP/relcheck.py" << 'PYIN'
import importlib.util, sys
spec = importlib.util.spec_from_file_location("db", sys.argv[1])
m = importlib.util.module_from_spec(spec)
sys.modules["db"] = m
import types
m.__name__ = "db"
src = open(sys.argv[1]).read().replace("if __name__ == '__main__':", "if False:")
exec(compile(src, sys.argv[1], "exec"), m.__dict__)
try:
    m.check_product_rel_path("binary_src", "../../etc/passwd")
    print("NOT-REJECTED")
except SystemExit:
    pass
PYIN
if python3 "$TMP/relcheck.py" "$HERE/deploy_board.py" 2>&1 | grep -q "safe product-relative"; then
  ok "binary_src '../..' rejected at runtime"
else bad "binary_src traversal NOT rejected at runtime"; python3 "$TMP/relcheck.py" "$HERE/deploy_board.py" 2>&1 | head -2; fi

echo "[2c] schema: python3.11 interpreter-family rejected"
sed 's|delegate: .*|delegate: ["python3.11", "x.py"]|' "$TMP/bad1.yaml" > "$TMP/bad5.yaml"
if python3 "$HERE/check-product-yaml.py" "$TMP/bad5.yaml" --mode schema >/dev/null 2>&1; then
  bad "python3.11 ACCEPTED"; else ok "python3.11 rejected"; fi

echo "[2b] schema: interpreter delegate + path traversal rejected"
sed 's|delegate: \["sh", "-c", .*|delegate: ["sh", "-c", "id"]|' "$TMP/bad1.yaml" > "$TMP/bad3.yaml"
if python3 "$HERE/check-product-yaml.py" "$TMP/bad3.yaml" --mode schema >/dev/null 2>&1; then
  bad "[\"sh\",\"-c\",\"id\"] ACCEPTED (must reject)"; else ok "sh -c delegate rejected"; fi
sed 's|delegate: .*|delegate: ["ok.sh"]|; s|binary_dest: /usr/bin/X|binary_dest: /usr/bin/X\n    closure_manifest: "../../outside.SHA256SUMS"|' "$TMP/bad1.yaml" > "$TMP/bad4.yaml"
if python3 "$HERE/check-product-yaml.py" "$TMP/bad4.yaml" --mode schema >/dev/null 2>&1; then
  bad "'../' closure_manifest ACCEPTED"; else ok "path-traversal manifest rejected"; fi

echo "[8] live-repo integration dry-run (drone cr8 must show drone-data SEED actions)"
DRONE_ROOT="${RZV_DRONE_ROOT:-$HOME/workspace/04_GIT/github/Renesas_RDK/rzv2h_drone_px4-private}"
if [ -f "$DRONE_ROOT/prepare_board.sh" ]; then
  # state-independent: match the env build type to the artifact's current stamp
  STYPE="$(grep -m1 '^TYPE=' "$DRONE_ROOT/Debug/BUILD_TYPE_STAMP" 2>/dev/null | cut -d= -f2- || true)"
  if CMAKE_BUILD_TYPE="${STYPE:-Debug}" python3 "$HERE/deploy_board.py" --product drone \
       --product-root "$DRONE_ROOT" --host 192.0.2.1 --dry-run cr8 > "$TMP/live.out" 2>&1; then
    if grep -q "Seeding drone-data" "$TMP/live.out" \
       && grep -q "etc/config.txt" "$TMP/live.out" \
       && grep -q "etc/extras.txt" "$TMP/live.out" \
       && grep -q "stamp-gate: CR8 artifact provenance verified" "$TMP/live.out"; then
      ok "live dry-run shows stamp-gate + bins + SEED actions"
    else bad "live dry-run missing seed/stamp lines"; grep -cE "Seeding|config.txt" "$TMP/live.out" || true; fi
  else bad "live dry-run failed"; tail -3 "$TMP/live.out"; fi
else
  echo "  SKIP: drone repo not present (set RZV_DRONE_ROOT)"
fi

echo; echo "RESULT: PASS=$PASS FAIL=$FAIL"
[ "$FAIL" = "0" ] || exit 1
