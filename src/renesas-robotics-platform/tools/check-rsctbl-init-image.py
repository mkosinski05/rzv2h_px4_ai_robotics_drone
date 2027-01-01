#!/usr/bin/env python3
# check-rsctbl-init-image.py — Phase E layer (b') compile-and-inspect oracle.
#
# The textual gate (check-openamp-memmap.py layer b) parses rsc_table.c; this
# tool inspects what the COMPILER actually produced: it locates the
# `resources_init` symbol in a compiled rsc_table.o (built with the product's
# exact CR8 flags) and decodes the initializer bytes, asserting the vdev/vring
# wiring against the canonical map. Compiler-resolved values — immune to
# formatting, macro indirection, and preprocessor branches.
#
# Usage:
#   check-rsctbl-init-image.py <rsc_table.o> [--objdump <tool>]
#   (default objdump: arm-none-eabi-objdump, must be on PATH)
#
# Struct layout (GNUC branch, pinned by RSCTBL_STATIC_ASSERTs in rsc_table.h):
#   0x00 ver  0x04 num  0x08 reserved[2]  0x10 offset[2]
#   0x18 rproc_mem{type,da,pa,len,flags}  0x2C vdev{type,id,notifyid,...}
#   0x44 vdev.status(u8)  0x48 vring0{da,align,num,notifyid,rsvd}
#   0x5C vring1{...}  0x70 reset_epoch  0x74 cr8_reset_ack_epoch  (size 0x78)
#
# Exit 0 = PASS, 1 = FAIL.

import re
import subprocess
import sys

ENTRY_SIZE = 0x78
NUM_ENTRIES = 2

# (vdev_notifyid, vring0_da, vring1_da) per entry; shared align/num for all.
EXPECT_ENTRY = [
    (0, 0x43000000, 0x43050000),
    (1, 0x43100000, 0x43150000),
]
VRING_ALIGN = 0x100
VRING_NUM_BUFS = 1024
RPROC_MEM_DA = 0x43000000
RPROC_MEM_LEN = 0x00800000
VIRTIO_ID_RPMSG = 7


def die(msg):
    print("FAIL: " + msg)
    sys.exit(1)


def run(cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
    except (subprocess.CalledProcessError, FileNotFoundError) as e:
        die("cannot run %s: %s" % (" ".join(cmd), e))


def main(argv):
    if len(argv) < 2:
        die("usage: check-rsctbl-init-image.py <rsc_table.o> [--objdump <tool>]")
    obj = argv[1]
    objdump = "arm-none-eabi-objdump"
    if "--objdump" in argv:
        objdump = argv[argv.index("--objdump") + 1]

    # Locate the symbol: <value> <flags> <section> <size> resources_init
    symtab = run([objdump, "-t", obj])
    m = re.search(r"^([0-9a-f]+)\s+.*?\s+(\S+)\s+([0-9a-f]+)\s+resources_init\s*$",
                  symtab, re.M)
    if not m:
        die("symbol resources_init not found in %s (fail-closed)" % obj)
    sym_off, section, sym_size = int(m.group(1), 16), m.group(2), int(m.group(3), 16)
    if sym_size != ENTRY_SIZE * NUM_ENTRIES:
        die("resources_init size 0x%X, expected 0x%X — struct layout changed?"
            % (sym_size, ENTRY_SIZE * NUM_ENTRIES))

    # Dump the section and extract the symbol's bytes.
    dump = run([objdump, "-s", "-j", section, obj])
    data = {}
    for line in dump.splitlines():
        lm = re.match(r"^ ([0-9a-f]+) ((?:[0-9a-f]{2,8} ?){1,4}) ", line)
        if not lm:
            continue
        addr = int(lm.group(1), 16)
        hexbytes = lm.group(2).replace(" ", "")
        for i in range(0, len(hexbytes), 2):
            data[addr + i // 2] = int(hexbytes[i:i + 2], 16)

    def u32(off):
        b = [data.get(sym_off + off + i) for i in range(4)]
        if None in b:
            die("bytes at offset 0x%X not present in section dump (fail-closed)" % off)
        return b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24)

    errors = []

    def expect(entry, off, want, what):
        got = u32(entry * ENTRY_SIZE + off)
        if got != want:
            errors.append("entry %d %s @+0x%02X = 0x%X, expected 0x%X"
                          % (entry, what, off, got, want))

    for e in range(NUM_ENTRIES):
        notify, v0_da, v1_da = EXPECT_ENTRY[e]
        expect(e, 0x00, 1, "version")
        expect(e, 0x04, 2, "num_entries")
        expect(e, 0x10, 0x18, "offset[0] (rproc_mem)")
        expect(e, 0x14, 0x2C, "offset[1] (rpmsg_vdev)")
        expect(e, 0x1C, RPROC_MEM_DA, "rproc_mem.da")
        expect(e, 0x20, RPROC_MEM_DA, "rproc_mem.pa")
        expect(e, 0x24, RPROC_MEM_LEN, "rproc_mem.len")
        expect(e, 0x30, VIRTIO_ID_RPMSG, "vdev.id")
        expect(e, 0x34, notify, "vdev.notifyid")
        expect(e, 0x48, v0_da, "vring0.da")
        expect(e, 0x4C, VRING_ALIGN, "vring0.align")
        expect(e, 0x50, VRING_NUM_BUFS, "vring0.num")
        expect(e, 0x54, notify, "vring0.notifyid")
        expect(e, 0x5C, v1_da, "vring1.da")
        expect(e, 0x60, VRING_ALIGN, "vring1.align")
        expect(e, 0x64, VRING_NUM_BUFS, "vring1.num")
        expect(e, 0x68, notify, "vring1.notifyid")
        expect(e, 0x70, 0, "reset_epoch (init image)")
        expect(e, 0x74, 0, "cr8_reset_ack_epoch (init image)")

    if errors:
        print("FAIL: resources_init image does not match the canonical map:")
        for err in errors:
            print("  - " + err)
        return 1
    print("rsctbl-init-image gate: PASS (%s: resources_init wiring matches the "
          "canonical OpenAMP map)" % obj)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
