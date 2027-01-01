#!/usr/bin/env bash
# Phase B0 gate: a CR8 DDS firmware must bind a STRONG cr8_dds_product_config
# (the weak disabled default winning = product config missing = FAIL).
# Usage: check-dds-config-binding.sh <elf> [nm-tool]   (DDS builds only)
set -euo pipefail
ELF="${1:?usage: check-dds-config-binding.sh <elf> [nm]}"
NM="${2:-nm}"
sym="$("$NM" "$ELF" 2>/dev/null | grep -E ' (T|W) cr8_dds_product_config$' || true)"
[ -n "$sym" ] || { echo "FAIL(dds-config-binding): cr8_dds_product_config NOT in $ELF (DDS build without the config seam?)"; exit 1; }
case "$sym" in
  *" T "*) echo "PASS(dds-config-binding): STRONG cr8_dds_product_config bound";;
  *" W "*) echo "FAIL(dds-config-binding): WEAK default won — product config missing (DDS disabled-by-default shipped)"; exit 1;;
esac
