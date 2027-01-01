#!/usr/bin/env python3
# check-openamp-memmap.py — OpenAMP memory-map invariant gate (layout Phase E).
#
# The CR8<->CA55 OpenAMP map is hard-coded in several places that must always
# agree: OpenAMP_RPMsg_cfg.h (vring/SHM bases, UIO names), rsc_table.h (rsctbl
# window), rsc_table.c (resource-table initializer wiring), the CA55 agent's
# vrinfo[] ordering (platform_info.c), the CR8 MPU region tables
# (mpu_region_table.c) and — unhosted in these repos — the Linux DTB uio nodes.
# This gate pins everything hosted here. THE DTB IS NOT CHECKED: if you change
# any literal below you must change the DTB (and this gate) in lockstep.
#
# Four layers (design: docs/cr8-soc-platform-phase-e-plan.md §4.1):
#   (a) literals          — canonical #define values in the three headers
#   (b) structural wiring — resources_init[]: per-entry NOTIFYID + exclusive
#                           BASE0/BASE1 macro family, vring notify ids, offsets
#                           order (a BASE0/BASE1 swap keeps literals intact —
#                           only this layer catches it)
#   (c) agent ordering    — vrinfo[0] -> CTL_NAME0 before vrinfo[1] -> CTL_NAME1
#   (d) MPU containment   — CORE-AWARE: core0 and core1 tables are DIFFERENT;
#                           each is checked against its own expected map; the
#                           sdram-scratch containment applies to core0 only
#                           (the active core: products build _RZV_CORE=CR8_0)
#
# Usage:
#   check-openamp-memmap.py [extra-copy.h|.c ...]
# The platform copies are ALWAYS checked. Extra args (classified by basename,
# deduped by realpath) are checked IN ADDITION — product CI passes its own
# copies while they still exist; they can never displace the platform copies.
# All parsing is FAIL-CLOSED: anything unexpected is an error, not a skip.
#
# Exit 0 = PASS, 1 = FAIL/parse error.

import os
import re
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

PLATFORM_COPIES = [
    os.path.join(REPO_ROOT, "cr8", "openamp", "OpenAMP_RPMsg_cfg.h"),
    os.path.join(REPO_ROOT, "cr8", "openamp", "rsc_table.h"),
    os.path.join(REPO_ROOT, "cr8", "openamp", "rsc_table.c"),
    os.path.join(REPO_ROOT, "cr8", "openamp", "rzv_sdram_layout.h"),
    os.path.join(REPO_ROOT, "ca55", "agent", "core", "platform_info.c"),
    os.path.join(REPO_ROOT, "cr8", "runtime", "mpu_region_table.c"),
]

ERRORS = []


def fail(path, msg):
    ERRORS.append("%s: %s" % (os.path.relpath(path), msg))


def read(path):
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        return f.read()


# ── #define parsing ──────────────────────────────────────────────────────────

DEFINE_RE = re.compile(r"^\s*#\s*define\s+(\w+)\s+(.+?)\s*$", re.M)
NUM_RE = re.compile(r"^\(?\s*(0[xX][0-9a-fA-F]+|\d+)\s*[uU]?\s*\)?$")
STR_RE = re.compile(r'^\(?\s*"([^"]*)"\s*\)?$')


def parse_defines(text):
    """name -> replacement text, trailing // and /* */ comments stripped
    (first definition wins)."""
    out = {}
    for m in DEFINE_RE.finditer(text):
        val = re.sub(r"//.*$", "", m.group(2))
        val = re.sub(r"/\*.*?\*/", "", val).strip()
        out.setdefault(m.group(1), val)
    return out


def expect_num(path, defines, name, want):
    if name not in defines:
        fail(path, "missing #define %s" % name)
        return
    m = NUM_RE.match(defines[name])
    if not m:
        fail(path, "#define %s: cannot parse %r as a number (fail-closed)"
             % (name, defines[name]))
        return
    got = int(m.group(1), 0)
    if got != want:
        fail(path, "#define %s = 0x%X, expected 0x%X" % (name, got, want))


def expect_str(path, defines, name, want):
    if name not in defines:
        fail(path, "missing #define %s" % name)
        return
    m = STR_RE.match(defines[name])
    if not m:
        fail(path, "#define %s: cannot parse %r as a string (fail-closed)"
             % (name, defines[name]))
        return
    if m.group(1) != want:
        fail(path, '#define %s = "%s", expected "%s"' % (name, m.group(1), want))


# ── layer (a): literals ──────────────────────────────────────────────────────

VRING_SIZE = 0x100000
VRING_SHM_SIZE = 0x300000

CFG_NUMS = {
    "RPMSG_MEM_BASE": 0x43000000,
    "RPMSG_MEM_SIZE": 0x00800000,
    "VRING_SIZE": VRING_SIZE,
    "VRING_SHM_SIZE": VRING_SHM_SIZE,
    "CFG_RPMSG_SVCNO": 2,
    "CFG_VRING0_BASE0_PA": 0x43000000,
    "CFG_VRING1_BASE0_PA": 0x43050000,
    "CFG_VRING_SHM_BASE0_PA": 0x43200000,
    "CFG_VRING_ALIGN0": 0x100,
    "CFG_RPMSG_NUM_BUFS0": 1024,
    "VRING_NOTIFYID0": 0,
    "CFG_VRING0_BASE1_PA": 0x43100000,
    "CFG_VRING1_BASE1_PA": 0x43150000,
    "CFG_VRING_SHM_BASE1_PA": 0x43500000,
    "CFG_VRING_ALIGN1": 0x100,
    "CFG_RPMSG_NUM_BUFS1": 1024,
    "VRING_NOTIFYID1": 1,
}
CFG_STRS = {
    "CFG_RPMSG_SVC_NAME0": "rpmsg-service-0",
    "CFG_RPMSG_SVC_NAME1": "rpmsg-service-1",
    "CFG_VRING_CTL_NAME0": "43000000.vring-ctl0",
    "CFG_VRING_SHM_NAME0": "43200000.vring-shm0",
    "CFG_VRING_CTL_NAME1": "43100000.vring-ctl1",
    "CFG_VRING_SHM_NAME1": "43500000.vring-shm1",
}


def active_conditions_at(text, pos):
    """Conservative #if stack tracking: returns the raw condition lines of the
    preprocessor blocks open at byte offset pos. Fail-closed callers treat a
    parse anomaly (negative depth) as an error via the 'BROKEN' sentinel."""
    stack = []
    for m in re.finditer(r"^[ \t]*#[ \t]*(if|ifdef|ifndef|elif|else|endif)\b(.*)$",
                         text[:pos], re.M):
        kind = m.group(1)
        if kind in ("if", "ifdef", "ifndef"):
            stack.append(kind + m.group(2))
        elif kind in ("elif", "else"):
            if not stack:
                return ["BROKEN"]
            stack[-1] = kind + m.group(2)
        else:  # endif
            if not stack:
                return ["BROKEN"]
            stack.pop()
    return stack


def check_cfg(path, is_canonical):
    text = read(path)
    defines = parse_defines(text)
    for k, v in CFG_NUMS.items():
        expect_num(path, defines, k, v)
    for k, v in CFG_STRS.items():
        expect_str(path, defines, k, v)
    # Logger channel: value pinned wherever defined; the CANONICAL copy must
    # additionally gate it behind CONFIG_RPMSG_LOGGER (products opt in with -D).
    m = re.search(r"^[ \t]*#[ \t]*define[ \t]+CFG_RPMSG_SVC_NAME2[ \t]+(.+?)[ \t]*$",
                  text, re.M)
    if m:
        sm = STR_RE.match(m.group(1))
        if not sm or sm.group(1) != "rpmsg-logger-1":
            fail(path, "CFG_RPMSG_SVC_NAME2 must be \"rpmsg-logger-0\", got %r"
                 % m.group(1))
        if is_canonical:
            conds = active_conditions_at(text, m.start())
            if conds == ["BROKEN"]:
                fail(path, "unbalanced preprocessor conditionals (fail-closed)")
            elif not any("CONFIG_RPMSG_LOGGER" in c for c in conds):
                fail(path, "canonical CFG_RPMSG_SVC_NAME2 must be inside the "
                           "CONFIG_RPMSG_LOGGER branch")
    elif is_canonical:
        fail(path, "canonical cfg must define CFG_RPMSG_SVC_NAME2 "
                   "(gated behind CONFIG_RPMSG_LOGGER)")


RSCTBL_NUMS = {
    "CFG_RSCTBL_MEM_PA": 0x42F00000,
    "CFG_RSCTBL_MAP_SIZE": 0x1000,
    "NUM_VRINGS": 2,
    "NUM_TABLE_ENTRIES": 2,
    "NO_RESOURCE_ENTRIES": 2,
    "VIRTIO_ID_RPMSG_": 7,
}


def check_rsctbl_h(path):
    defines = parse_defines(read(path))
    for k, v in RSCTBL_NUMS.items():
        expect_num(path, defines, k, v)
    expect_str(path, defines, "CFG_RSCTBL_DEV_NAME", "42f00000.rsctbl")


SDRAM_SCRATCH_START = 0x41700000
SDRAM_SCRATCH_END = 0x41800000
SDRAM_NUMS = {
    "RZV_SDRAM_SCRATCH_START": SDRAM_SCRATCH_START,
    "RZV_SDRAM_SCRATCH_END": SDRAM_SCRATCH_END,
    "RZV_SDRAM_CMDS_SIZE_ADDR": 0x41700000,
    "RZV_SDRAM_CMDS_DATA_ADDR": 0x41700008,
    "RZV_SDRAM_CMDS_REGION_END": 0x41710000,
    "RZV_SDRAM_PARAMS_SIZE_ADDR": 0x41710000,
    "RZV_SDRAM_PARAMS_DATA_ADDR": 0x41710008,
    "RZV_SDRAM_PARAMS_REGION_END": 0x41720000,
    "RZV_SDRAM_CONFIG_SIZE_ADDR": 0x41720000,
    "RZV_SDRAM_CONFIG_DATA_ADDR": 0x41720008,
    "RZV_SDRAM_CONFIG_REGION_END": 0x41730000,
    "RZV_SDRAM_EXTRAS_SIZE_ADDR": 0x41730000,
    "RZV_SDRAM_EXTRAS_DATA_ADDR": 0x41730008,
    "RZV_SDRAM_EXTRAS_REGION_END": 0x41740000,
    "RZV_SDRAM_LOGGER_SHM_ADDR": 0x41740000,
    "RZV_SDRAM_LOGGER_SHM_BYTES": 0x80000,
    "RZV_SDRAM_LOGGER_STREAM_COUNT": 2,
}


def check_sdram_layout(path):
    defines = parse_defines(read(path))
    for k, v in SDRAM_NUMS.items():
        expect_num(path, defines, k, v)


# ── layer (b): resources_init structural wiring ──────────────────────────────

FAM0 = ["VRING_NOTIFYID0", "CFG_VRING0_BASE0_PA", "CFG_VRING1_BASE0_PA",
        "CFG_VRING_ALIGN0", "CFG_RPMSG_NUM_BUFS0"]
FAM1 = ["VRING_NOTIFYID1", "CFG_VRING0_BASE1_PA", "CFG_VRING1_BASE1_PA",
        "CFG_VRING_ALIGN1", "CFG_RPMSG_NUM_BUFS1"]


def split_initializer_entries(path, text):
    """Return the top-level {...} entry spans of the resources_init initializer."""
    m = re.search(r"\bresources_init\s*\[\s*\]\s*=\s*\{", text)
    if not m:
        fail(path, "resources_init initializer not found (fail-closed)")
        return None
    i = m.end()  # just past the opening '{' of the array initializer
    depth = 1
    entries = []
    entry_start = None
    while i < len(text):
        c = text[i]
        if c == "{":
            depth += 1
            if depth == 2:
                entry_start = i
        elif c == "}":
            depth -= 1
            if depth == 1 and entry_start is not None:
                entries.append(text[entry_start:i + 1])
                entry_start = None
            elif depth == 0:
                return entries
        i += 1
    fail(path, "unbalanced braces in resources_init (fail-closed)")
    return None


VRING_LINE_RE = re.compile(
    r"\{\s*(CFG_VRING[01]_BASE([01])_PA)\s*,\s*CFG_VRING_ALIGN([01])\s*,"
    r"\s*CFG_RPMSG_NUM_BUFS([01])\s*,\s*([01])\s*,\s*0\s*\}")


def check_rsctbl_c(path):
    text = read(path)
    entries = split_initializer_entries(path, text)
    if entries is None:
        return
    if len(entries) != 2:
        fail(path, "resources_init must have exactly 2 entries, found %d"
             % len(entries))
        return
    families = [FAM0, FAM1]
    for idx, entry in enumerate(entries):
        own, other = families[idx], families[1 - idx]
        for ident in own:
            if not re.search(r"\b%s\b" % ident, entry):
                fail(path, "entry %d missing required identifier %s" % (idx, ident))
        for ident in other:
            if re.search(r"\b%s\b" % ident, entry):
                fail(path, "entry %d contains CROSS-FAMILY identifier %s "
                           "(BASE0/BASE1 swap?)" % (idx, ident))
        # offsets order: rproc_mem before rpmsg_vdev
        po = entry.find("rproc_mem")
        vo = entry.find("rpmsg_vdev")
        if po < 0 or vo < 0 or po > vo:
            fail(path, "entry %d: offsetof order must be rproc_mem then rpmsg_vdev"
                 % idx)
        # rproc_mem entry shape
        if not re.search(r"\{\s*RSC_RPROC_MEM\s*,\s*RPMSG_MEM_BASE\s*,"
                         r"\s*RPMSG_MEM_BASE\s*,\s*RPMSG_MEM_SIZE\s*,\s*0\s*\}",
                         entry):
            fail(path, "entry %d: rproc_mem initializer shape unexpected" % idx)
        # vdev line
        if not re.search(r"RSC_VDEV\s*,\s*VIRTIO_ID_RPMSG_\s*,\s*VRING_NOTIFYID%d"
                         % idx, entry):
            fail(path, "entry %d: vdev must use VRING_NOTIFYID%d" % (idx, idx))
        # vring lines: BASEn family + per-vring notify id == entry index.
        # Both the __GNUC__ and __ICCARM__ branches contribute lines here.
        vlines = VRING_LINE_RE.findall(entry)
        if len(vlines) < 2:
            fail(path, "entry %d: expected >=2 parseable vring initializer lines, "
                       "found %d (fail-closed)" % (idx, len(vlines)))
        for name, base_fam, align_fam, bufs_fam, vnotify in vlines:
            if not (base_fam == align_fam == bufs_fam == str(idx)):
                fail(path, "entry %d: vring line %s mixes macro families" % (idx, name))
            if vnotify != str(idx):
                fail(path, "entry %d: vring line %s notify id %s, expected %d"
                     % (idx, name, vnotify, idx))


# ── layer (c): agent vrinfo[] ordering ───────────────────────────────────────

def check_agent_vrinfo(path):
    text = read(path)
    m = re.search(r"\bvrinfo\s*\[\s*CFG_RPMSG_SVCNO\s*\]\s*=\s*\{", text)
    if not m:
        fail(path, "vrinfo[] initializer not found (fail-closed)")
        return
    # span: brace-match from the initializer's opening brace
    i = m.end()
    depth = 1
    start = i
    while i < len(text) and depth > 0:
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
        i += 1
    span = text[start:i]
    for n0, n1 in (("CFG_VRING_CTL_NAME0", "CFG_VRING_CTL_NAME1"),
                   ("CFG_VRING_SHM_NAME0", "CFG_VRING_SHM_NAME1")):
        c0, c1 = span.count(n0), span.count(n1)
        if c0 != 1 or c1 != 1:
            fail(path, "vrinfo[] must reference %s and %s exactly once each "
                       "(got %d/%d)" % (n0, n1, c0, c1))
        elif span.find(n0) > span.find(n1):
            fail(path, "vrinfo[] order wrong: %s must precede %s "
                       "(index 0 must map to vdev0)" % (n0, n1))


# ── layer (d): MPU region tables (CORE-AWARE) ────────────────────────────────

SIZE_TOKENS = {"BSP_MPU_SIZE_8KB": 0x2000, "BSP_MPU_SIZE_128KB": 0x20000,
               "BSP_MPU_SIZE_256KB": 0x40000,
               "BSP_MPU_SIZE_8MB": 0x800000, "BSP_MPU_SIZE_16MB": 0x1000000,
               "BSP_MPU_SIZE_256MB": 0x10000000}

# Logger option-B D3: when a product defines CONFIG_RPMSG_LOGGER (drone), core0
# additionally carries the two non-cacheable shareable 256KB stream windows.
# 0x41740000 is only 256KB-aligned -> TWO regions, one per stream.
LOGGER_SHM_ADDR = 0x41740000
MPU_EXPECT_LOGGER_CORE0 = {
    11: (LOGGER_SHM_ADDR, "BSP_MPU_SIZE_256KB", False, True),
    12: (LOGGER_SHM_ADDR + 0x40000, "BSP_MPU_SIZE_256KB", False, True),
}

# (base, size_token, cacheable, shareable) per region per core.
MPU_EXPECT = {
    "core0": {
        6: (0x40800000, "BSP_MPU_SIZE_8MB", True, False),
        7: (0x41800000, "BSP_MPU_SIZE_8MB", False, False),
        8: (0x42F00000, "BSP_MPU_SIZE_8KB", False, True),
        9: (0x43000000, "BSP_MPU_SIZE_16MB", False, True),
        10: (0x41000000, "BSP_MPU_SIZE_8MB", True, False),
    },
    "core1": {
        6: (0x41800000, "BSP_MPU_SIZE_8MB", True, False),
        7: (0x42800000, "BSP_MPU_SIZE_8MB", False, False),
        8: (0x42F00000, "BSP_MPU_SIZE_8KB", False, True),
        9: (0x43000000, "BSP_MPU_SIZE_16MB", False, True),
        10: (0x42000000, "BSP_MPU_SIZE_8MB", True, False),
    },
}

MPU_ENTRY_RE = re.compile(
    r"\{\s*(\d+)\s*,[^{}]*?\}", re.S)


def parse_mpu_table(path, table_text, core_label):
    """region number -> (base, size_token, cacheable, shareable)."""
    regions = {}
    for em in MPU_ENTRY_RE.finditer(table_text):
        entry = em.group(0)
        num = int(em.group(1))
        bm = re.search(r"(0[xX][0-9a-fA-F]+)", entry[entry.find(",") :])
        if not bm:
            fail(path, "%s region %d: no base address parsed (fail-closed)"
                 % (core_label, num))
            continue
        base = int(bm.group(1), 16)
        sm = re.search(r"\b(BSP_MPU_SIZE_\w+)\b", entry)
        size_token = sm.group(1) if sm else None
        cacheable = "INNER_ENABLE" in entry
        noncache = "INNER_DISABLE" in entry and "INNER_ENABLE" not in entry
        shareable = re.search(r"\bBSP_MPU_ATTR_S\b", entry) is not None
        if num in regions:
            fail(path, "%s: duplicate region %d (fail-closed)" % (core_label, num))
        regions[num] = (base, size_token, cacheable, noncache, shareable)
    return regions


LOGGER_GUARD_RE = re.compile(
    r"#if\s+defined\(CONFIG_RPMSG_LOGGER\)\s*\n(.*?)\n#else\s*\n(.*?)\n#endif\s*/\*\s*CONFIG_RPMSG_LOGGER\s*\*/",
    re.S)


def resolve_logger_guard(text, enabled):
    """Textually resolve the CONFIG_RPMSG_LOGGER guard to one branch.
    Fail-closed: the caller verifies the guard count it expects."""
    def pick(m):
        return m.group(1) if enabled else m.group(2)
    return LOGGER_GUARD_RE.subn(pick, text)


def check_mpu(path):
    raw = read(path)
    guard_count = len(LOGGER_GUARD_RE.findall(raw))
    if guard_count != 1:
        fail(path, "expected exactly ONE CONFIG_RPMSG_LOGGER guard block in the MPU "
                   "table (found %d) — fail-closed" % guard_count)
        return
    for logger_on in (False, True):
        text, _n = resolve_logger_guard(raw, logger_on)
        _check_mpu_view(path, text, logger_on)


def _check_mpu_view(path, text, logger_on):
    view = "logger-ON" if logger_on else "logger-OFF"
    marks = [(m.start(), m.group(1)) for m in
             re.finditer(r"/\*\s*MPU definition table for CR8 (core\d)\s*\*/", text)]
    if [lbl for _, lbl in marks] != ["core0", "core1"]:
        fail(path, "expected exactly the core0 then core1 table markers, got %r "
                   "(fail-closed)" % [lbl for _, lbl in marks])
        return
    spans = {"core0": text[marks[0][0]:marks[1][0]], "core1": text[marks[1][0]:]}
    parsed = {}
    for core, span in spans.items():
        regions = parse_mpu_table(path, span, "%s/%s" % (core, view))
        parsed[core] = regions
        expect = dict(MPU_EXPECT[core])
        if logger_on and core == "core0":
            expect.update(MPU_EXPECT_LOGGER_CORE0)
        elif core == "core0":
            # logger-OFF view: regions 11/12 must be the zero "No use" entries
            for num in (11, 12):
                if num in regions and regions[num][0] != 0:
                    fail(path, "%s %s: region %d must be a zero entry when "
                               "CONFIG_RPMSG_LOGGER is off (WL byte-identity)"
                         % (core, view, num))
        for num, (ebase, esize, ecache, eshare) in expect.items():
            if num not in regions:
                fail(path, "%s: region %d not found" % (core, num))
                continue
            base, size_token, cacheable, noncache, shareable = regions[num]
            if base != ebase:
                fail(path, "%s region %d base 0x%X, expected 0x%X"
                     % (core, num, base, ebase))
            if size_token != esize:
                fail(path, "%s region %d size %s, expected %s"
                     % (core, num, size_token, esize))
            if ecache and not cacheable:
                fail(path, "%s region %d must be CACHEABLE (INNER_ENABLE)" % (core, num))
            if not ecache and not noncache:
                fail(path, "%s region %d must be NON-CACHEABLE (INNER_DISABLE)"
                     % (core, num))
            if eshare != shareable:
                fail(path, "%s region %d shareable(BSP_MPU_ATTR_S)=%s, expected %s"
                     % (core, num, shareable, eshare))

    # Containment cross-checks (computed from the SAME literals layer (a) pins).
    def window(core, num):
        base, size_token, _c, _n, _s = parsed[core][num]
        return base, base + SIZE_TOKENS[size_token]

    for core in ("core0", "core1"):
        if any(n not in parsed[core] for n in (8, 9)):
            continue  # already failed above
        r8 = window(core, 8)
        if not (r8[0] <= 0x42F00000 and 0x42F00000 + 0x1000 <= r8[1]):
            fail(path, "%s: rsctbl window not contained in region 8" % core)
        r9 = window(core, 9)
        for base, size in ((0x43000000, VRING_SIZE), (0x43050000, VRING_SIZE),
                           (0x43200000, VRING_SHM_SIZE), (0x43100000, VRING_SIZE),
                           (0x43150000, VRING_SIZE), (0x43500000, VRING_SHM_SIZE)):
            if not (r9[0] <= base and base + size <= r9[1]):
                fail(path, "%s: vring/SHM window 0x%X+0x%X not contained in region 9"
                     % (core, base, size))
    # core0-only: sdram scratch sits in the CACHEABLE extension (current truth;
    # consumers do explicit cache maintenance) and abuts the non-cacheable base.
    if 10 in parsed.get("core0", {}) and 7 in parsed["core0"]:
        r10 = window("core0", 10)
        if not (r10[0] <= SDRAM_SCRATCH_START and SDRAM_SCRATCH_END <= r10[1]):
            fail(path, "core0: sdram scratch window not contained in region 10")
        if parsed["core0"][7][0] != SDRAM_SCRATCH_END:
            fail(path, "core0: region 7 base must equal the scratch window end "
                       "(0x%X)" % SDRAM_SCRATCH_END)
    # Logger option-B D3 (logger-ON view): the two stream windows must tile
    # exactly [LOGGER_SHM_ADDR, +512KB) and sit inside region 10's window
    # (which their higher region numbers override to non-cacheable).
    if logger_on and all(n in parsed.get("core0", {}) for n in (10, 11, 12)):
        r10 = window("core0", 10)
        w11 = window("core0", 11)
        w12 = window("core0", 12)
        if w11[1] != w12[0]:
            fail(path, "core0/%s: logger regions 11+12 must tile contiguously" % view)
        if (w11[0], w12[1]) != (LOGGER_SHM_ADDR, LOGGER_SHM_ADDR + 0x80000):
            fail(path, "core0/%s: logger windows must cover exactly "
                       "[0x%X..0x%X)" % (view, LOGGER_SHM_ADDR, LOGGER_SHM_ADDR + 0x80000))
        if not (r10[0] <= w11[0] and w12[1] <= r10[1]):
            fail(path, "core0/%s: logger windows not inside region 10 window" % view)

    # NOTE (documented asymmetry): the scratch window is NOT inside core1's
    # cacheable map; running the OpenAMP/sdram-layout stack on core1 needs review.


# ── main ─────────────────────────────────────────────────────────────────────

CHECKERS = {
    "OpenAMP_RPMsg_cfg.h": lambda p: check_cfg(p, is_canonical=is_platform(p)),
    "rsc_table.h": check_rsctbl_h,
    "rsc_table.c": check_rsctbl_c,
    "rzv_sdram_layout.h": check_sdram_layout,
    "platform_info.c": check_agent_vrinfo,
    "mpu_region_table.c": check_mpu,
}


def is_platform(path):
    return os.path.realpath(path).startswith(os.path.realpath(REPO_ROOT) + os.sep)


def main(argv):
    copies, seen = [], set()
    for p in PLATFORM_COPIES + argv[1:]:
        rp = os.path.realpath(p)
        if rp not in seen:
            seen.add(rp)
            copies.append(p)
    missing = [p for p in copies if not os.path.isfile(p)]
    if missing:
        for p in missing:
            print("FAIL: missing file: %s" % p)
        return 1
    checked = 0
    for path in copies:
        base = os.path.basename(path)
        if base not in CHECKERS:
            print("FAIL: %s: unknown copy class %r (fail-closed)" % (path, base))
            return 1
        # The CR8-runtime platform_info.c (cr8/runtime) has no vrinfo[]; only
        # the agent copy participates in layer (c). Guard against misuse.
        if base == "platform_info.c" and "vrinfo" not in read(path):
            print("FAIL: %s: no vrinfo[] — pass the AGENT platform_info.c" % path)
            return 1
        CHECKERS[base](path)
        checked += 1
    if ERRORS:
        print("FAIL: OpenAMP memory-map invariants violated:")
        for e in ERRORS:
            print("  - " + e)
        return 1
    print("openamp-memmap gate: PASS (%d copies checked; DTB unhosted — keep in "
          "lockstep manually)" % checked)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
