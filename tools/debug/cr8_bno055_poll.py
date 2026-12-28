# Is the BNO055 actually being polled, and is it publishing sensor_mag?
#
# Reads the BNO055 work item's run counter and its sensor_mag publication
# twice, 3 s apart (gdb detaches in between so PX4 runs normally), and prints
# the deltas. Read-only. Run with the J-Link server on 127.0.0.1:2331:
#
#   arm-none-eabi-gdb -batch -nx Debug/rzv2h_px4_freertos.elf \
#       -ex "target remote 127.0.0.1:2331" -x tools/debug/cr8_bno055_poll.py

import time
import gdb

SERVER = "127.0.0.1:2331"
WAIT_S = 3.0


def out(s=""):
    gdb.write(s + "\n")


def find_bno055():
    node = gdb.parse_and_eval("i2c_spi_module_instances._head")
    inf = gdb.selected_inferior()
    for _ in range(64):
        if int(node) == 0:
            return None
        inst = node.dereference()
        raw = inf.read_memory(int(inst["_module_name"]), 16).tobytes()
        if raw.split(b"\0", 1)[0] == b"bno055":
            # Base (I2CSPIInstance*) -> derived (BNO055*), letting gdb adjust the pointer.
            return gdb.parse_and_eval("(BNO055 *)(I2CSPIInstance *)%d" % int(node))
        node = inst["_list_node_sibling"]
    return None


def sample():
    b = find_bno055()
    if b is None:
        return None
    d = b.dereference()
    s = {
        "tick": int(gdb.parse_and_eval("xTickCount")),
        "run_count": int(d["_run_count"]),
        "first_run": int(d["_time_first_run"]),
        "period": int(d["_call"]["period"]),
        "deadline": int(d["_call"]["deadline"]),
        "wq": int(d["_wq"]),
        "item": int(b),
    }
    # Which work queue thread runs it
    try:
        wq = d["_wq"].dereference()
        s["wq_name"] = wq["_config"]["name"].string()
    except Exception:
        s["wq_name"] = "<unknown>"
    # sensor_mag publication
    h = int(d["_px4_mag"]["_sensor_pub"]["_handle"])
    s["advertised"] = h != 0
    if h:
        node = gdb.parse_and_eval("(uORB::DeviceNode *)%d" % h).dereference()
        gen = int(node["_generation"]["_value"])
        s["generation"] = gen
        s["data_valid"] = bool(node["_data_valid"])
        try:
            qsize = int(node["_meta"]["o_queue"])
        except Exception:
            qsize = 1
        if int(node["_data"]) and gen > 0:
            idx = (gen - 1) % max(qsize, 1)
            m = gdb.parse_and_eval("((sensor_mag_s *)%d)[%d]" % (int(node["_data"]), idx))
            s["mag"] = (int(m["timestamp"]), int(m["device_id"]),
                        float(m["x"]), float(m["y"]), float(m["z"]), int(m["error_count"]))
    s["comms_errors"] = None
    try:
        pc = d["_comms_errors"].cast(gdb.lookup_type("struct perf_ctr_count").pointer())
        s["comms_errors"] = int(pc.dereference()["event_count"])
    except Exception:
        pass
    return s


def show(tag, s):
    out("[%s] tick=%d ms  run_count=%d  period=%d us  deadline=%d  first_run=%d  wq=%s"
        % (tag, s["tick"], s["run_count"], s["period"], s["deadline"], s["first_run"], s["wq_name"]))
    if not s["advertised"]:
        out("      sensor_mag NOT advertised (driver never published)")
    else:
        out("      sensor_mag generation=%d data_valid=%s comms_errors=%s"
            % (s.get("generation", -1), s.get("data_valid"), s["comms_errors"]))
        if "mag" in s:
            ts, dev, x, y, z, ec = s["mag"]
            out("      last sample: ts=%d dev_id=0x%x  x=%.4f y=%.4f z=%.4f gauss  |B|=%.3f  err=%d"
                % (ts, dev, x, y, z, (x * x + y * y + z * z) ** 0.5, ec))


a = sample()
if a is None:
    out("No bno055 instance in i2c_spi_module_instances -> driver not running.")
else:
    show("t0", a)
    gdb.execute("detach")
    time.sleep(WAIT_S)
    gdb.execute("target remote " + SERVER)
    b = sample()
    show("t1", b)
    dt_ms = b["tick"] - a["tick"]
    runs = b["run_count"] - a["run_count"]
    gens = b.get("generation", 0) - a.get("generation", 0)
    out("")
    out("Over %d ms: RunImpl ran %d times (expected ~%d at %d us period), sensor_mag published %d times."
        % (dt_ms, runs, dt_ms * 1000 // max(a["period"], 1) if a["period"] else 0, a["period"], gens))
    if runs == 0:
        if a["period"] == 0:
            out("VERDICT: never scheduled - ScheduleOnInterval() was not armed (period=0).")
        else:
            out("VERDICT: scheduled but NOT running - its work queue thread (%s) is not servicing it."
                % a["wq_name"])
    elif gens == 0:
        out("VERDICT: polled, but nothing published - every RunImpl() returns early (I2C read failing?).")
    else:
        out("VERDICT: BNO055 IS being polled and is publishing sensor_mag.")
        out("If PX4 still does not use it, the problem is downstream (sensors / EKF2 mag selection,")
        out("CAL_MAG* calibration / priority), not the driver.")
    gdb.execute("detach")
