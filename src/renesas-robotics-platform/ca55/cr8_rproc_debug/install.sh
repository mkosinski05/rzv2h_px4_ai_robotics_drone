#!/bin/bash
# One-time board setup for CR8 dynamic reload (any RZ/V2H RDK project).
# Deploys the prebuilt module + forged ELF, loads the module. The cr8_0 DT node is
# expected to already be in the project's DEFAULT DTB (inject once with
# inject_cr8_rproc_node.py and reflash/redeploy the DTB) — this script does NOT touch the DTB.
#
#   ./install.sh <BOARD_IP>
#
# After this, use reload.sh for the iterate loop.
set -euo pipefail

HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
BOARD="${1:?usage: install.sh <BOARD_IP>}"
SSH=(ssh -o ConnectTimeout=8 -o BatchMode=yes "root@$BOARD")
KO="$HERE/rz_cr8_rproc.ko"

[ -f "$KO" ] || { echo "missing $KO (run build.sh to rebuild for current kernel)"; exit 1; }

# vermagic sanity: module must match the board's running kernel
BV="$("${SSH[@]}" 'uname -r')"
MV="$(strings "$KO" | sed -n 's/^vermagic=//p' | awk '{print $1}')"
echo "board kernel: $BV   module vermagic: $MV"
[ "$BV" = "$MV" ] || { echo "VERMAGIC MISMATCH -> rebuild module: ./build.sh (set KDIR to $BV kernel-devel)"; exit 1; }

echo ">> forge ELF from this project's Debug/*.bin"
"$HERE/mk_rproc_elf.sh" >/dev/null
ls -la "$HERE/rzv2h_px4_freertos_rproc.elf"

echo ">> deploy module + ELF"
"${SSH[@]}" 'mkdir -p /lib/modules/$(uname -r)/extra'
scp -o ConnectTimeout=8 -o BatchMode=yes "$KO" "root@$BOARD:/lib/modules/$BV/extra/" >/dev/null
scp -o ConnectTimeout=8 -o BatchMode=yes "$HERE/rzv2h_px4_freertos_rproc.elf" "root@$BOARD:/lib/firmware/" >/dev/null

echo ">> load module"
"${SSH[@]}" "
  depmod -a 2>/dev/null || true
  grep -q cr8_0 /proc/device-tree/soc/cr8_0/name 2>/dev/null || \
    echo 'WARN: cr8_0 node not in booted DTB — inject it into the default DTB + reflash (inject_cr8_rproc_node.py)'
  modprobe rz_cr8_rproc 2>/dev/null || insmod /lib/modules/$BV/extra/rz_cr8_rproc.ko
  for d in /sys/class/remoteproc/remoteproc*; do echo \"  \$(basename \$d) name=\$(cat \$d/name) state=\$(cat \$d/state)\"; done
"
echo ">> done. Iterate with: ./reload.sh $BOARD"
