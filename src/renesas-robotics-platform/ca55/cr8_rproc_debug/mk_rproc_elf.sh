#!/bin/bash
# Forge a clean, remoteproc-loadable CR8 ELF from the firmware .bin artifacts.
#
# The full Debug/rzv2h_px4_freertos.elf is ~198 MB (debug info) and has malformed program
# headers (giant NOBITS-spanning PT_LOAD segments) that remoteproc cannot load. Instead we
# wrap the two binary blobs U-Boot already loads into two well-formed PT_LOAD segments:
#   ITCM  : _itcm.bin  -> 0x12040000  (CR8 ITCM, AXI-visible; matches cr8_0_tcm carveout)
#   SDRAM : _sdram.bin -> 0x41008000  (sdram_text+sdram_data, contiguous; inside cr8_0_ddr)
# No .resource_table yet (NOBITS in firmware) -> CR8 boots+runs but no Linux-side rpmsg vdev;
# that needs the linker NOBITS->PROGBITS change + a firmware rebuild (separate step).
set -euo pipefail

HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
REPO="$(cd "$HERE/../../../.." && pwd)"   # drone repo root
DBG="${DBG:-$REPO/Debug}"
OUT="${OUT:-$HERE/rzv2h_px4_freertos_rproc.elf}"

TC=/opt/toolchains/gcc_arm/13_3-Rel1/arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi/bin
OBJCOPY="$TC/arm-none-eabi-objcopy"
LD="$TC/arm-none-eabi-ld"
READELF="$TC/arm-none-eabi-readelf"

ITCM_BIN="$DBG/rzv2h_px4_freertos_itcm.bin"
SDRAM_BIN="$DBG/rzv2h_px4_freertos_sdram.bin"
[ -f "$ITCM_BIN" ] || { echo "missing $ITCM_BIN (run compile.sh first)"; exit 1; }
[ -f "$SDRAM_BIN" ] || { echo "missing $SDRAM_BIN"; exit 1; }

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

# Wrap each blob into a relocatable object with a named section.
"$OBJCOPY" -I binary -O elf32-littlearm -B arm \
	--rename-section .data=.itcm_blob,alloc,load,contents,code \
	"$ITCM_BIN" "$TMP/itcm.o"
"$OBJCOPY" -I binary -O elf32-littlearm -B arm \
	--rename-section .data=.sdram_blob,alloc,load,contents,data \
	"$SDRAM_BIN" "$TMP/sdram.o"

cat > "$TMP/rproc.lds" <<'LDS'
OUTPUT_FORMAT("elf32-littlearm")
OUTPUT_ARCH(arm)
ENTRY(_cr8_entry)
PHDRS {
	itcm  PT_LOAD FLAGS(5);   /* R E */
	sdram PT_LOAD FLAGS(7);   /* RWE */
}
SECTIONS {
	. = 0x12040000;
	_cr8_entry = .;
	.itcm  : { KEEP(*(.itcm_blob)) }  :itcm
	. = 0x41008000;
	.sdram : { KEEP(*(.sdram_blob)) } :sdram
	/DISCARD/ : { *(.ARM.attributes) *(.note*) *(.comment) }
}
LDS

"$LD" -T "$TMP/rproc.lds" "$TMP/itcm.o" "$TMP/sdram.o" -o "$OUT"

echo "=== program headers of $OUT ==="
"$READELF" -l "$OUT" | sed -n '1,20p'
echo "=== size ==="
ls -la "$OUT"
