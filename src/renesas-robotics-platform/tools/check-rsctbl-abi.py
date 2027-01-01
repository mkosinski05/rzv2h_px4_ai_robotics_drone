#!/usr/bin/env python3
# check-rsctbl-abi.py — Phase C0.1 cross-copy ABI drift guard for the shared
# OpenAMP resource table (rsc_table.h).
#
# The reset_epoch handshake (Phase B2) reads/writes two u32 fields at FIXED
# shared-DRAM offsets from BOTH cores (CA55 agent + CR8 firmware). Several copies
# of rsc_table.h must agree byte-for-byte on that tail layout and on the rsctbl
# placement constants, or IPC silently corrupts instead of failing. The in-header
# RSCTBL_STATIC_ASSERTs catch drift at BUILD time per copy; this tool catches it at
# CI time ACROSS copies (and across repos) BEFORE anything is built — including the
# cross-repo case where the WL product copies are checked against the consumed
# platform copies.
#
# Usage:
#   check-rsctbl-abi.py [extra_rsc_table.h ...]
#     The two platform copies (core agent + openamp/CR8) are ALWAYS checked.
#     Any paths passed as args are checked IN ADDITION (deduped) — they never
#     replace the platform copies, so the cross-repo guard can't be defeated by
#     passing only the consumer's copies. In WL CI, pass the WL copies, e.g.:
#       check-rsctbl-abi.py src/soc_platform/rsc_table.h uXRCE_DDS_Agent/src/rsc_table.h
#     (then all 4 are compared together).
#
#   Exit 0 = PASS (all copies agree and match the required ABI)
#   Exit 1 = FAIL (drift or missing invariant; offending files printed)
#   Exit 2 = usage / file-not-found error
#
# Requires Python 3.6+, stdlib only.
import os
import re
import sys

# --- The canonical ABI contract (Phase B2 reset_epoch handshake) -------------
# These are the load-bearing invariants. Any copy that disagrees fails CI.
REQUIRED = {
    "CFG_RSCTBL_MEM_PA":   0x42F00000,   # shared rsctbl physical base
    "CFG_RSCTBL_MAP_SIZE": 0x00001000,   # mapped window (4 KB)
    "VIRTIO_ID_RPMSG_":    7,            # vdev0 virtio device id
    "NUM_VRINGS":          2,
    "NO_RESOURCE_ENTRIES": 2,
    "NUM_TABLE_ENTRIES":   2,            # part of the remoteproc parser contract
}
# Required RSCTBL_STATIC_ASSERT offset/size literals, per member.
REQUIRED_OFFSETS = {
    "reset_epoch":         0x70,         # CA55-written
    "cr8_reset_ack_epoch": 0x74,         # CR8-written
}
REQUIRED_SIZEOF = 0x78
REQUIRED_STATUS_OFFSET = 0x44           # rpmsg_vdev.status (B2 reads/writes it directly)
# The tail fields must be declared with EXACTLY this type, in this order.
TAIL_FIELD_ORDER = ["reset_epoch", "cr8_reset_ack_epoch"]
FIELD_TYPE = "uint32_t"

# Default copies, relative to the platform repo root (parent of tools/).
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_COPIES = [
    os.path.join(REPO_ROOT, "ca55", "agent", "core", "rsc_table.h"),
    os.path.join(REPO_ROOT, "cr8", "openamp", "rsc_table.h"),
]


def _int(tok):
    """Parse a C integer literal (0x.., decimal), stripping U/L suffixes."""
    tok = tok.strip().rstrip("uUlL")
    return int(tok, 0)


def parse_header(path):
    """Extract the ABI-relevant facts from one rsc_table.h. Returns (facts, errors)."""
    errors = []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        text = f.read()

    facts = {}

    # #define CONST  (value)   — first definition wins
    for name in list(REQUIRED):
        m = re.search(
            r"#\s*define\s+" + re.escape(name) + r"\s+\(?\s*(0[xX][0-9a-fA-F]+|\d+)",
            text,
        )
        if not m:
            errors.append(f"missing #define {name}")
        else:
            try:
                facts[name] = _int(m.group(1))
            except ValueError:
                errors.append(f"unparseable #define {name} = {m.group(1)!r}")

    # Both compiler branches must be present (GNUC/CC_ARM and ICCARM).
    facts["has_gnuc"] = bool(re.search(r"defined\(__CC_ARM\)\s*\|\|\s*defined\(__GNUC__\)", text))
    facts["has_iccarm"] = "__ICCARM__" in text
    if not facts["has_gnuc"]:
        errors.append("missing __GNUC__/__CC_ARM branch")
    if not facts["has_iccarm"]:
        errors.append("missing __ICCARM__ branch")

    # The two tail fields must appear in BOTH branches with the EXACT type
    # (uint32_t) → at least twice each. A stale assert + a wrong-width field must
    # not slip past the pre-build checker.
    typed_positions = {}
    for member in TAIL_FIELD_ORDER:
        matches = list(re.finditer(
            r"\b" + re.escape(FIELD_TYPE) + r"\s+" + re.escape(member) + r"\s*;", text
        ))
        if len(matches) < 2:
            errors.append(
                f"tail field '{FIELD_TYPE} {member};' declared {len(matches)} time(s) "
                f"(expected >=2: GNUC + IAR branch, with exact type)"
            )
        typed_positions[member] = matches[0].start() if matches else None

    # Ordering: reset_epoch must precede cr8_reset_ack_epoch in each branch
    # (first occurrence is enough given the >=2 + offset asserts).
    a, b = (typed_positions.get(m) for m in TAIL_FIELD_ORDER)
    if a is not None and b is not None and not (a < b):
        errors.append(
            f"tail field order wrong: '{TAIL_FIELD_ORDER[0]}' must precede "
            f"'{TAIL_FIELD_ORDER[1]}'"
        )

    # rpmsg_vdev.status offset assert (B2 writes status directly). Require the
    # FULL expression (vdev base + status-within-vdev), branch struct name varies
    # (fw_rsc_vdev / my_fw_rsc_vdev). Matching the whole expr — not a bare
    # offsetof(..., status) — prevents a copy from asserting status against the
    # wrong base struct.
    m = re.search(
        r"offsetof\(\s*struct\s+remote_resource_table\s*,\s*rpmsg_vdev\s*\)\s*"
        r"\+\s*offsetof\(\s*struct\s+\w+\s*,\s*status\s*\)\s*==\s*(0[xX][0-9a-fA-F]+|\d+)",
        text,
    )
    if not m:
        errors.append("missing/malformed rpmsg_vdev.status offset static_assert "
                       "(expected 'offsetof(remote_resource_table,rpmsg_vdev)+offsetof(<vdev>,status)==0x44')")
    else:
        facts["status_offset"] = _int(m.group(1))
        if facts["status_offset"] != REQUIRED_STATUS_OFFSET:
            errors.append(
                f"rpmsg_vdev.status offset asserted as {facts['status_offset']:#x}, "
                f"ABI requires {REQUIRED_STATUS_OFFSET:#x}"
            )

    # RSCTBL_STATIC_ASSERT(offsetof(..., MEMBER) == LIT, ...)
    for member, want in REQUIRED_OFFSETS.items():
        m = re.search(
            r"offsetof\(\s*struct\s+remote_resource_table\s*,\s*"
            + re.escape(member) + r"\s*\)\s*==\s*(0[xX][0-9a-fA-F]+|\d+)",
            text,
        )
        if not m:
            errors.append(f"missing offsetof static_assert for '{member}'")
        else:
            got = _int(m.group(1))
            facts[f"offset:{member}"] = got
            if got != want:
                errors.append(
                    f"offsetof('{member}') asserted as {got:#x}, ABI requires {want:#x}"
                )

    # RSCTBL_STATIC_ASSERT(sizeof(struct remote_resource_table) == LIT, ...)
    m = re.search(
        r"sizeof\(\s*struct\s+remote_resource_table\s*\)\s*==\s*(0[xX][0-9a-fA-F]+|\d+)",
        text,
    )
    if not m:
        errors.append("missing sizeof static_assert")
    else:
        facts["sizeof"] = _int(m.group(1))
        if facts["sizeof"] != REQUIRED_SIZEOF:
            errors.append(
                f"sizeof asserted as {facts['sizeof']:#x}, ABI requires {REQUIRED_SIZEOF:#x}"
            )

    return facts, errors


def check_required(facts):
    """Check one file's facts against the absolute ABI requirements."""
    errs = []
    for name, want in REQUIRED.items():
        if name in facts and facts[name] != want:
            errs.append(f"{name} = {facts[name]:#x}, ABI requires {want:#x}")
    return errs


def signature(facts):
    """The cross-copy comparable ABI signature (the bits that MUST match everywhere)."""
    keys = (
        list(REQUIRED)
        + ["sizeof", "status_offset"]
        + [f"offset:{m}" for m in REQUIRED_OFFSETS]
        + ["has_gnuc", "has_iccarm"]
    )
    return tuple((k, facts.get(k)) for k in keys)


def main(argv):
    # Additive: platform copies are ALWAYS checked; args add to them (deduped,
    # by real path, order preserved). Passing only the consumer copies can never
    # drop the platform copies from the comparison.
    copies = []
    seen = set()
    for p in list(DEFAULT_COPIES) + argv[1:]:
        rp = os.path.realpath(p)
        if rp not in seen:
            seen.add(rp)
            copies.append(p)
    missing = [p for p in copies if not os.path.isfile(p)]
    if missing:
        for p in missing:
            print(f"ERROR: rsc_table.h not found: {p}", file=sys.stderr)
        return 2

    failed = False
    sigs = {}
    for path in copies:
        facts, errors = parse_header(path)
        errors += check_required(facts)
        rel = os.path.relpath(path, os.getcwd())
        if errors:
            failed = True
            print(f"FAIL {rel}:")
            for e in errors:
                print(f"    - {e}")
        else:
            print(f"ok   {rel}  (reset_epoch@{facts.get('offset:reset_epoch'):#x} "
                  f"ack@{facts.get('offset:cr8_reset_ack_epoch'):#x} "
                  f"sizeof={facts.get('sizeof'):#x})")
        sigs[rel] = signature(facts)

    # Cross-copy agreement: every signature must be identical.
    distinct = set(sigs.values())
    if len(distinct) > 1:
        failed = True
        print("\nFAIL: rsc_table.h copies DISAGREE on the shared ABI:")
        for rel, sig in sigs.items():
            print(f"    {rel}: {dict(sig)}")

    if failed:
        print("\nrsc_table ABI drift check: FAIL", file=sys.stderr)
        return 1
    print(f"\nrsc_table ABI drift check: PASS ({len(copies)} copies agree)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
