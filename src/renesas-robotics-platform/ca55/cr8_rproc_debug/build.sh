#!/bin/bash
# Cross-build the DEBUG CR8 remoteproc module against the board's 6.10.14 kernel-devel tree.
#
# The board kernel has MODVERSIONS and MODULE_SIG OFF, so the only load-time gate is the
# vermagic string (matched by building against this exact tree); the compiler version need
# not match the one that built the kernel.
set -euo pipefail

HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"

# Kernel build tree (override with KDIR=...)
KDIR="${KDIR:-/home/chung/workspace/04_GIT/yocto_kernel_headers/build}"

# Cross toolchain: poky aarch64 (override with CROSS_COMPILE=... and prepend its dir to PATH)
POKY_BIN="/opt/toolchains/poky/3.1.31/sysroots/x86_64-pokysdk-linux/usr/bin/aarch64-poky-linux"
if [ -z "${CROSS_COMPILE:-}" ]; then
	export PATH="$POKY_BIN:$PATH"
	CROSS_COMPILE="aarch64-poky-linux-"
fi

echo "KDIR=$KDIR"
echo "CROSS_COMPILE=$CROSS_COMPILE  ($(${CROSS_COMPILE}gcc --version 2>/dev/null | head -1))"

make -C "$KDIR" M="$HERE" ARCH=arm64 CROSS_COMPILE="$CROSS_COMPILE" modules "$@"

echo "---"
ls -la "$HERE"/rz_cr8_rproc.ko 2>/dev/null && \
	"${CROSS_COMPILE}objdump" -h "$HERE"/rz_cr8_rproc.ko >/dev/null 2>&1 && \
	echo "OK: rz_cr8_rproc.ko built"
