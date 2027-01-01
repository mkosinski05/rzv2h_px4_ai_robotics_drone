#!/usr/bin/env python3
# check-logger-stream-abi.py — ABI gate for the shared CR8<->CA55 logger stream header
# (shared/logger/rpmsg_logger_stream_abi.h).
#
# The CR8 firmware (C) and the CA55 agent (C++) exchange log_stream_hdr over RPMsg and share
# logger_shm_ctrl rings in SDRAM at FIXED offsets. This gate compiles a probe that includes the
# shared header under BOTH C and C++ and asserts the full ABI: message-type values, magic, chunk
# size, sizeof/offsetof of every field, ring geometry vs rzv_sdram_layout.h, and little-endianness.
# L1 of docs/rpmsg-logger-option-b-design.md de-duplicated two hand-maintained copies into the
# shared header — this gate prevents silent re-drift.
#
# Exit 0 = PASS (C and C++ agree and match the canonical ABI). Exit 1 = drift. Exit 2 = tooling.
# Requires a host C and C++ compiler (cc / c++). stdlib only.

import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ABI = os.path.normpath(os.path.join(HERE, "..", "shared", "logger", "rpmsg_logger_stream_abi.h"))

# --- Canonical ABI contract (load-bearing; must match the shared header) ---------------------
MSG_VALUES = {
    "LOG_STREAM_MSG_WRITE": 0x01,
    "LOG_STREAM_MSG_FLUSH": 0x02,
    "LOG_STREAM_MSG_KICK": 0x03,
    "LOG_STREAM_MSG_FLUSH_ACK": 0x04,
    "LOG_STREAM_MSG_FSYNC": 0x05,
    "LOG_STREAM_MSG_FSYNC_ACK": 0x06,
}
MAGIC = 0x4C4F4753
MAX_CHUNK = 488
HDR_SIZEOF = 8
HDR_OFFSETS = {"msg_type": 0, "reserved": 1, "data_len": 2, "ca55_fd": 4}
CTRL_SIZEOF = 0x40000          # RZV_SDRAM_LOGGER_STREAM_BYTES (256 KB)
CTRL_OFFSETS = {
    "magic": 0, "buffer_size": 4, "head": 8, "tail": 12,
    "dropped_bytes": 16, "active_fd": 20, "reserved": 24, "data": 32,
}
REGION_SIZEOF = 0x80000        # RZV_SDRAM_LOGGER_SHM_BYTES (512 KB)
STREAM_COUNT = 2
SHM_ADDR = 0x41740000


def gen_probe():
    lines = [
        '#include "%s"' % ABI,
        "#include <stddef.h>",
        "#include <stdio.h>",
        "#define CK(cond, name) do { if (!(cond)) { printf(\"FAIL %s\\n\", name); rc = 1; } } while (0)",
        "int main(void) {",
        "  int rc = 0;",
    ]
    for name, val in MSG_VALUES.items():
        lines.append('  CK(%s == %#x, "%s");' % (name, val, name))
    lines.append('  CK(LOG_SHM_MAGIC == %#xU, "LOG_SHM_MAGIC");' % MAGIC)
    lines.append('  CK(LOG_STREAM_MAX_CHUNK == %du, "LOG_STREAM_MAX_CHUNK");' % MAX_CHUNK)
    lines.append('  CK(sizeof(struct log_stream_hdr) == %d, "sizeof(log_stream_hdr)");' % HDR_SIZEOF)
    for f, off in HDR_OFFSETS.items():
        lines.append('  CK(offsetof(struct log_stream_hdr, %s) == %d, "hdr.%s");' % (f, off, f))
    lines.append('  CK(sizeof(struct logger_shm_ctrl) == %#x, "sizeof(logger_shm_ctrl)");' % CTRL_SIZEOF)
    for f, off in CTRL_OFFSETS.items():
        lines.append('  CK(offsetof(struct logger_shm_ctrl, %s) == %d, "ctrl.%s");' % (f, off, f))
    lines.append('  CK(sizeof(struct logger_shm_region) == %#x, "sizeof(logger_shm_region)");' % REGION_SIZEOF)
    lines.append('  CK(RZV_SDRAM_LOGGER_STREAM_COUNT == %du, "STREAM_COUNT");' % STREAM_COUNT)
    lines.append('  CK(RZV_SDRAM_LOGGER_SHM_ADDR == %#xu, "SHM_ADDR");' % SHM_ADDR)
    # Little-endian check (both cores are LE; the wire/SHM ABI assumes it).
    lines.append("  union { uint32_t u; uint8_t b[4]; } le; le.u = 1;")
    lines.append('  CK(le.b[0] == 1, "little-endian");')
    lines.append("  if (rc == 0) printf(\"ok\\n\");")
    lines.append("  return rc;")
    lines.append("}")
    return "\n".join(lines) + "\n"


def run_probe(lang):
    comp = "cc" if lang == "c" else "c++"
    std = "-std=c11" if lang == "c" else "-std=c++14"
    suffix = ".c" if lang == "c" else ".cpp"
    with tempfile.TemporaryDirectory() as td:
        src = os.path.join(td, "probe" + suffix)
        exe = os.path.join(td, "probe")
        with open(src, "w") as f:
            f.write(gen_probe())
        r = subprocess.run([comp, std, "-Wall", "-Werror", src, "-o", exe],
                           capture_output=True, text=True)
        if r.returncode != 0:
            print("[logger-stream-abi] %s compile FAILED (static_assert drift?):" % lang)
            print(r.stderr.strip())
            return 1
        r = subprocess.run([exe], capture_output=True, text=True)
        if r.returncode != 0 or "ok" not in r.stdout:
            print("[logger-stream-abi] %s runtime asserts FAILED:" % lang)
            print(r.stdout.strip())
            return 1
    return 0


def main():
    if not os.path.isfile(ABI):
        print("[logger-stream-abi] header missing: %s" % ABI)
        return 2
    rc = 0
    for lang in ("c", "c++"):
        rc |= run_probe(lang)
    if rc == 0:
        print("logger stream ABI check: PASS (C and C++ probes agree with the canonical ABI)")
    return rc


if __name__ == "__main__":
    sys.exit(main())
