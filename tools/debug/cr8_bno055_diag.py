# Read-only CR8 snapshot: why is the BNO055 not being polled by PX4?
#
# Usage (J-Link GDB server already running on 127.0.0.1:2331, started with
# -noreset -nohalt so the running firmware is not disturbed):
#
#   arm-none-eabi-gdb -batch -nx Debug/rzv2h_px4_freertos.elf \
#       -ex "target remote 127.0.0.1:2331" -x tools/debug/cr8_bno055_diag.py
#
# The CPU is halted only for the few seconds it takes to read memory, then
# gdb detaches and the CR8 keeps running. Nothing is written to the target.
# The ELF must be the same build that is running on the board.

import gdb

TEXT_LO, TEXT_HI = 0x41008000, 0x41008000 + 0x1A00D8   # SDRAM .text (readelf LOAD R E)
STACK_SCAN_WORDS = 768
MAX_FRAMES = 14


def out(s=""):
    gdb.write(s + "\n")


def val(expr):
    try:
        return gdb.parse_and_eval(expr)
    except gdb.error as e:
        return None


def cstr(v, maxlen=40):
    """Read a NUL-terminated C string from target memory (stops at the first NUL)."""
    try:
        addr = int(v)
        if addr == 0:
            return "<null>"
        raw = gdb.selected_inferior().read_memory(addr, maxlen).tobytes()
        return raw.split(b"\0", 1)[0].decode("ascii", "replace")
    except Exception:
        return "<unreadable>"


def section(t):
    out("")
    out("=" * 72)
    out(t)
    out("=" * 72)


# ---------------------------------------------------------------- uptime
section("1. Uptime")
ticks = val("xTickCount")
out("xTickCount = %s ticks (1 tick = 1 ms) -> %.1f s since CR8 start"
    % (int(ticks), int(ticks) / 1000.0) if ticks is not None else "xTickCount unreadable")

# ---------------------------------------------------------------- driver list
section("2. PX4 I2C/SPI driver instances (i2c_spi_module_instances)")
names = []
node = val("i2c_spi_module_instances._head")
count = 0
while node is not None and int(node) != 0 and count < 64:
    try:
        inst = node.dereference()
        name = cstr(inst["_module_name"])
        bus = int(inst["_bus"])
        addr = int(inst["_i2c_address"]) & 0xFF
        opt = str(inst["_bus_option"])
        names.append(name)
        out("  %-14s bus=%-2d addr=0x%02x option=%s" % (name, bus, addr, opt))
        node = inst["_list_node_sibling"]
    except gdb.error as e:
        out("  <list walk failed: %s>" % e)
        break
    count += 1
if count == 0:
    out("  (no I2C/SPI driver instances at all)")

# ---------------------------------------------------------------- perf counters
section("3. Perf counters mentioning bno055 / i2c / bmm150")
pc = val("perf_counters.head")
seen = 0
n = 0
while pc is not None and int(pc) != 0 and n < 2048:
    try:
        hdr = pc.cast(gdb.lookup_type("struct perf_ctr_header").pointer()).dereference()
        name = cstr(hdr["name"], 64)
        low = name.lower()
        if "bno055" in low or "i2c" in low or "bmm150" in low:
            ctype = str(hdr["type"])
            extra = ""
            if ctype.endswith("PC_COUNT"):
                cnt = pc.cast(gdb.lookup_type("struct perf_ctr_count").pointer()).dereference()
                extra = " count=%d" % int(cnt["event_count"])
            out("  %-40s %s%s" % (name, ctype, extra))
            seen += 1
        pc = hdr["link"]["flink"]
    except gdb.error as e:
        out("  <perf walk failed: %s>" % e)
        break
    n += 1
if seen == 0:
    out("  (none found)")

# ---------------------------------------------------------------- i2c backend
section("4. I2C backend (i2c_fsp_backend.c)")
for sym in ("g_i2c_current_addr", "g_i2c_last_error_addr", "g_i2c_recovery_count"):
    v = val(sym)
    out("  %-24s = %s" % (sym, ("0x%x" % int(v)) if v is not None else "<n/a>"))

# ---------------------------------------------------------------- tasks
section("5. FreeRTOS tasks (state, name, functions found on the task stack)")
tcb_t = gdb.lookup_type("struct tskTaskControlBlock").pointer()
inf = gdb.selected_inferior()
cur = val("pxCurrentTCB")
cur_addr = int(cur) if cur is not None else 0


def walk_list(expr):
    lst = val(expr)
    if lst is None:
        return []
    res = []
    try:
        n = int(lst["uxNumberOfItems"])
        end = lst["xListEnd"].address
        item = lst["xListEnd"]["pxNext"]
        for _ in range(min(n, 128)):
            if int(item) == int(end):
                break
            owner = item.dereference()["pvOwner"]
            res.append(owner.cast(tcb_t))
            item = item.dereference()["pxNext"]
    except gdb.error:
        pass
    return res


def stack_funcs(tcb):
    """Heuristic backtrace: code addresses saved on the (suspended) task stack."""
    funcs = []
    try:
        top = int(tcb.dereference()["pxTopOfStack"])
        mem = inf.read_memory(top, STACK_SCAN_WORDS * 4).tobytes()
    except Exception:
        return ["<stack unreadable>"]
    for i in range(0, len(mem), 4):
        w = int.from_bytes(mem[i:i + 4], "little")
        if TEXT_LO <= w < TEXT_HI:
            blk = gdb.block_for_pc(w & ~1)
            f = blk.function if blk is not None else None
            while blk is not None and f is None:
                blk = blk.superblock
                f = blk.function if blk is not None else None
            name = f.print_name if f is not None else None
            if name and (not funcs or funcs[-1] != name):
                funcs.append(name)
        if len(funcs) >= MAX_FRAMES:
            break
    return funcs


groups = [("RUNNING/READY", ["pxReadyTasksLists[%d]" % p for p in range(31, -1, -1)]),
          ("PENDING-READY", ["xPendingReadyList"]),
          ("BLOCKED(delay/wait)", ["xDelayedTaskList1", "xDelayedTaskList2"]),
          ("SUSPENDED/BLOCKED-forever", ["xSuspendedTaskList"]),
          ("DELETED", ["xTasksWaitingTermination"])]

starter_alive = False
interesting = ("px4", "start", "init", "rcs", "bno", "i2c", "wq:")
for state, lists in groups:
    for l in lists:
        for t in walk_list(l):
            tcb = t.dereference()
            name = cstr(tcb["pcTaskName"].address.cast(gdb.lookup_type("char").pointer()), 16)
            prio = int(tcb["uxPriority"])
            mark = " <== CPU was here" if int(t) == cur_addr else ""
            out("  [%-26s] prio=%-2d %-16s%s" % (state, prio, name, mark))
            if "starter" in name.lower():
                starter_alive = True
            if any(k in name.lower() for k in interesting) and int(t) != cur_addr:
                for f in stack_funcs(t):
                    out("        - " + f)

section("5b. Backtrace of the task that was running when gdb halted the CPU")
try:
    gdb.execute("bt 12")
except gdb.error as e:
    out("  bt failed: %s" % e)

# ---------------------------------------------------------------- verdict
section("6. Verdict")
has_bno = any(n == "bno055" for n in names)
has_bmm = any(n == "bmm150" for n in names)
if has_bno:
    out("BNO055 driver instance EXISTS -> it is scheduled every 50 ms.")
    out("Check section 3: 'bno055: comms errors' rising = every poll fails on I2C.")
elif has_bmm:
    out("rcS got past the sensor block (bmm150 is running) but there is NO bno055")
    out("instance -> 'bno055 start' ran and failed (probe/Configure). With a")
    out("failed probe the driver deletes itself, so it is never polled. Look at")
    out("g_i2c_last_error_addr (0x28 = BNO055 transfers failed) and the boot log.")
elif starter_alive:
    out("No sensor drivers yet and the PX4 starter task is still alive -> boot is")
    out("stuck BEFORE/IN rcS. The functions listed under the starter task in")
    out("section 5 show where it is waiting.")
else:
    out("No BNO055 and no BMM150 instance. If the uptime is more than ~20 s, rcS")
    out("never reached the sensor drivers; see section 5 for where tasks wait.")

# Inside a live VS Code debug session, first run:  -exec set $cr8_diag_keep = 1
# so the script leaves your session attached (and halted) instead of detaching.
if gdb.convenience_variable("cr8_diag_keep") is None:
    try:
        gdb.execute("detach")   # J-Link resumes the CR8 on detach
    except gdb.error:
        pass
else:
    out("(staying attached: $cr8_diag_keep is set - press Continue to resume)")
