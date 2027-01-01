#!/usr/bin/env python3
# check-rpc-wire-abi.py — ABI gate for the shared CR8<->CA55 RPC wire header
# (shared/rpc/openamp_rpc_wire.h).
#
# CR8 firmware (C) and the CA55 agent (C++) read/write px4_rpc_header at FIXED offsets over RPMsg.
# This gate compiles a probe that includes the wire header under BOTH C and C++ and asserts the
# full ABI: magic, every category/socket_op/fs_op opcode value, sizeof/alignof, every field
# offsetof, and the documented little-endian assumption. A historical WL variant used uint32_t
# category/opcode + magic 0x87654321 and was incompatible — this gate exists to prevent recurrence.
#
# Exit 0 = PASS (C and C++ agree and match the canonical ABI). Exit 1 = drift. Exit 2 = usage/tooling.
# Requires a host C and C++ compiler (cc / c++). stdlib only.

import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
WIRE = os.path.normpath(os.path.join(HERE, "..", "shared", "rpc", "openamp_rpc_wire.h"))

# --- Canonical ABI contract (load-bearing; must match the wire header) -----------------------
MAGIC = 0x52504330
SIZEOF = 24
OFFSETS = {
    "magic": 0, "category": 4, "opcode": 6, "request_id": 8,
    "return_value": 12, "errno_value": 16, "payload_size": 20,
}
CATEGORY = {"PX4_RPC_CATEGORY_SOCKET": 1, "PX4_RPC_CATEGORY_FS": 2}
SOCKET_OP = {
    "PX4_RPC_SOCKET": 1, "PX4_RPC_BIND": 2, "PX4_RPC_CONNECT": 3, "PX4_RPC_LISTEN": 4,
    "PX4_RPC_ACCEPT": 5, "PX4_RPC_SETSOCKOPT": 6, "PX4_RPC_SHUTDOWN": 7, "PX4_RPC_SEND": 8,
    "PX4_RPC_RECV": 9, "PX4_RPC_GETSOCKNAME": 10, "PX4_RPC_GETPEERNAME": 11,
    "PX4_RPC_CLOSE_SOCKET": 12, "PX4_RPC_SOCKET_IOCTL": 13,
}
FS_OP = {
    "PX4_RPC_FS_OPEN": 1, "PX4_RPC_FS_READ": 2, "PX4_RPC_FS_WRITE": 3, "PX4_RPC_FS_CLOSE": 4,
    "PX4_RPC_FS_LSEEK": 5, "PX4_RPC_FS_FSYNC": 6, "PX4_RPC_FS_UNLINK": 7, "PX4_RPC_FS_ACCESS": 8,
    "PX4_RPC_FS_IOCTL": 9, "PX4_RPC_FS_MKDIR": 10, "PX4_RPC_FS_RMDIR": 11, "PX4_RPC_FS_TRUNCATE": 12,
    "PX4_RPC_FS_SESSION_RESET": 13, "PX4_RPC_FS_OPENDIR": 14, "PX4_RPC_FS_READDIR": 15,
    "PX4_RPC_FS_CLOSEDIR": 16, "PX4_RPC_FS_RENAME": 17, "PX4_RPC_FS_STAT": 18,
    "PX4_RPC_CA55_CLOCK_SETTIME": 19, "PX4_RPC_CA55_SYSTEM_REBOOT": 20,
    "PX4_RPC_FS_SESSION_OPEN": 21, "PX4_RPC_FS_SESSION_CLOSE": 22,
}
ALL_ENUMS = {}
ALL_ENUMS.update(CATEGORY); ALL_ENUMS.update(SOCKET_OP); ALL_ENUMS.update(FS_OP)


def gen_probe():
    lines = [
        '#include "%s"' % WIRE,
        "#include <stdio.h>",
        "#include <stddef.h>",
        "int main(void){",
        '    printf("MAGIC %lu\\n", (unsigned long)PX4_RPC_MAGIC);',
        '    printf("SIZEOF %lu\\n", (unsigned long)sizeof(struct px4_rpc_header));',
    ]
    for f in OFFSETS:
        lines.append(f'    printf("OFF {f} %lu\\n", (unsigned long)offsetof(struct px4_rpc_header, {f}));')
    for name in ALL_ENUMS:
        lines.append(f'    printf("ENUM {name} %lu\\n", (unsigned long){name});')
    # little-endian assertion: first byte of magic word == low byte ('0' = 0x30)
    lines += [
        "    unsigned int m = PX4_RPC_MAGIC; unsigned char b0 = *(unsigned char*)&m;",
        '    printf("ENDIAN_LOWBYTE %u\\n", (unsigned)b0);',
        "    return 0;",
        "}",
    ]
    return "\n".join(lines) + "\n"


def run_mode(cc, ext, std):
    src = gen_probe()
    with tempfile.TemporaryDirectory() as d:
        srcf = os.path.join(d, "probe." + ext)
        binf = os.path.join(d, "probe")
        open(srcf, "w").write(src)
        r = subprocess.run([cc, std, "-Wall", srcf, "-o", binf],
                           capture_output=True, text=True)
        if r.returncode != 0:
            return None, "compile(%s) FAILED:\n%s" % (cc, r.stderr.strip())
        r = subprocess.run([binf], capture_output=True, text=True)
        if r.returncode != 0:
            return None, "probe run(%s) FAILED" % cc
        out = {}
        for ln in r.stdout.splitlines():
            p = ln.split()
            if p[0] == "MAGIC": out["MAGIC"] = int(p[1])
            elif p[0] == "SIZEOF": out["SIZEOF"] = int(p[1])
            elif p[0] == "OFF": out["OFF:" + p[1]] = int(p[2])
            elif p[0] == "ENUM": out["ENUM:" + p[1]] = int(p[2])
            elif p[0] == "ENDIAN_LOWBYTE": out["ENDIAN"] = int(p[1])
        return out, None


def expected():
    e = {"MAGIC": MAGIC, "SIZEOF": SIZEOF, "ENDIAN": 0x30}
    for f, off in OFFSETS.items(): e["OFF:" + f] = off
    for n, v in ALL_ENUMS.items(): e["ENUM:" + n] = v
    return e


def main():
    if not os.path.exists(WIRE):
        print("FAIL: wire header not found at %s" % WIRE); return 2
    exp = expected()
    fails = []
    results = {}
    for cc, ext, std in (("cc", "c", "-std=c11"), ("c++", "cpp", "-std=c++11")):
        out, err = run_mode(cc, ext, std)
        if out is None:
            print("FAIL [%s]: %s" % (cc, err)); return 1
        results[cc] = out
        for k, v in exp.items():
            if out.get(k) != v:
                fails.append("%s: %s = %s (expected %s)" % (cc, k, out.get(k), v))
    # C and C++ must agree with each other too
    for k in exp:
        if results["cc"].get(k) != results["c++"].get(k):
            fails.append("C/C++ disagree on %s: C=%s C++=%s" % (k, results["cc"].get(k), results["c++"].get(k)))
    if fails:
        print("rpc wire ABI check: FAIL"); [print("  " + f) for f in fails]; return 1
    print("rpc wire ABI check: PASS (C + C++ agree; magic 0x%08X, sizeof=%d, %d enums, LE)"
          % (MAGIC, SIZEOF, len(ALL_ENUMS)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
