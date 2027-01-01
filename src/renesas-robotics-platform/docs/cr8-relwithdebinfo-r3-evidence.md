# PR-R3 evidence — RelWithDebInfo board campaign on .141 (2026-06-11, bench, props off)

> Per plan rev5 (codex: "R3 bench deployment may start" after the R2 fixes — landed +
> negative-tested, drone `e0da173`, platform `e132557`). All deploys went through the
> R2 gates LIVE: RelWithDebInfo row PASS **without override**, BUILD_TYPE_STAMP
> provenance verified at every deploy-cr8. Backups: `.preR3` (Debug-family
> sdram `c2c7fa37` + itcm `9ad998dd`) kept on the board. FIELD flights remain on the
> validated Debug family until the OWNER flight gate — this campaign is bench-only.

## 1. Artifacts under test

| build | sdram | md5 | gate |
|---|---|---|---|
| Debug baseline (board state before campaign) | 2,134,092 | c2c7fa37 | validated family |
| **-O2 plain (campaign artifact)** | 1,877,028 | 7422f9ec | RelWithDebInfo row PASS, no override |
| -O2 + telemetry (CONFIG_RZV_MEM_TELEMETRY=ON + PX4_ENABLE_STACK_MONITOR=ON) | 1,877,228 | 519e89cc | RelWithDebInfo row PASS |
| Debug + telemetry (same toggles) | — | 03105dda | Debug row PASS |
| **-O2 + telemetry (SOAK artifact — REBUILD of the row above)** | 1,877,228 | da1ae15a | RelWithDebInfo row PASS, GATE=pass |

**Artifact identity (codex R3-confirm P1):** `519e89cc` and `da1ae15a` are two BUILDS
of the SAME source + flags (drone `8040ca2`-era tree, identical size 1,877,228,
identical PX4/TOP flag digests `51be75d3…`/`f2c1c929…`, identical manifest
`c112064b…`): the artifact md5 changes on EVERY rebuild via the repo's
build-timestamp mechanism (P0 §6 finding). Family identity is size band + digests +
stamp BY DESIGN (P0/R2). The stack/uxrce comparison measurements (§5) ran on
`519e89cc`; the 9 h 45 soak + end-of-soak stream ran on the rebuild `da1ae15a` —
same family row, GATE=pass, no override, both.

(Telemetry toggles change neither the flag digest — defines are not part of it by
design — nor the libpx4.a manifest; both telemetry builds passed their family rows.)

## 2. Functional + rates (pre/post, same measurement, same bench)

| metric | Debug | -O2 | note |
|---|---|---|---|
| boot RPC file ops (param load etc.) | 2412 | **2412 — exact match on ALL 6 enumerated boots** | (1) -O2 plain first boot; (2) -O2 plain after stream-revert; (3) -O2-telemetry; (4) Debug-telemetry; (5) -O2 plain soak-restore; (6) -O2-telemetry soak-start. Corrected per codex (was loosely "4/5 boots"). |
| /fmu topics | 51 | 51 | |
| vehicle_status | 1.769 Hz | 1.917 Hz | |
| vehicle_attitude | 88.0 Hz | **96.3 Hz** (3×, window 200; an initial 59.8 reading was post-boot discovery transient) | |
| vehicle_local_position | 88.0 Hz | 94.8–97.6 Hz | |
| sensor_combined | 86.0 Hz | 95.1 Hz | |
| agent restart reconnect | — | 3/3, /fmu=51 each, 0 crash | |
| journal errors | 0 | 0 | |

Rates rise ~+10% across the board (more CR8 headroom at -O2 pushing the DDS bridge
faster) — no regression anywhere.

## 3. Logger-B STREAM on -O2

sess334: **487,003 msgs / 0 dropouts / pyulog CLEAN** (23.5 MB in ~4 min — a higher
write rate than the Debug-family L4 session, consistent with the faster producers);
in-session 60 s `[RPC][TIME]` capture = **0 lines** (full RPC bypass); bind
`rpmsg-logger-1` dest=0x2, SHM sanitized, flush thread up. SD arm pattern reverted
after the session (`commander arm -f` GONE, SDLOG_MODE re-commented; `.preR3log`
backups consumed by the revert).

## 4. OpenAMP / transport counters (uxrce_dds_client periodic status)

| counter | Debug-tele | -O2-tele |
|---|---|---|
| transport errors | 0/0 | 0/0 |
| RX ring drops | 0 | 0 |
| RX ring peak | 5/16 | **2/16** |
| time sync | converged | converged |

## 5. Stack high-water per task (the R2-agreed floors)

Method: `PX4_ENABLE_STACK_MONITOR=ON` dumps all-task watermarks every 10 s to SEGGER
RTT; read from the CA55 over `/dev/mem` with a word-aligned O_SYNC reader acting as
the RTT host (consumes RdOff; no J-Link needed — tool: `/tmp` script, reproducible,
see §7). min-over-snapshots per task, 28 tasks, BOTH families same protocol:

- **ALL FLOORS PASS** — no flight-critical task <1024 B (lowest critical:
  `drdy_def` 7,820 B), no >30% regression, no non-critical <512 B.
- Deltas are ±2% across 27/28 tasks — -O2 does NOT change stack high-water materially.
- One large IMPROVEMENT: `wq:rate_ctrl` 14,636 → **25,984 B free (+77% headroom)** —
  the -O2 frames of the rate-control work-queue path are much smaller (this is also
  the subsystem with the largest explicit-`-O0`→`-O2` delta risk named in R1 — it
  IMPROVED, not regressed).
- Kernel housekeeping stacks (IDLE 756→764, Tmr Svc 728→728) are config-sized and
  family-independent.

Full per-task table (min-over-snapshots, bytes free; floors: critical <1024 B or
>30% regression = FAIL, non-critical <512 B = FAIL):

| task | class | Debug min-free | -O2 min-free | delta | verdict |
|---|---|---|---|---|---|
| IDLE | kernel | 756 | 764 | +1.1% | PASS |
| Tmr Svc | kernel | 728 | 728 | 0.0% | PASS |
| commander | critical | 50,788 | 50,376 | -0.8% | PASS |
| dataman | non-crit | 49,464 | 49,496 | +0.1% | PASS |
| drdy_def | critical | 7,788 | 7,820 | +0.4% | PASS |
| gps | non-crit | 49,944 | 49,880 | -0.1% | PASS |
| hpwork | critical | 32,180 | 32,244 | +0.2% | PASS |
| log_writer_file | critical | 28,212 | 28,204 | -0.0% | PASS |
| logger | critical | 49,896 | 49,992 | +0.2% | PASS |
| lpwork | non-crit | 32,180 | 32,164 | -0.0% | PASS |
| mavlink_if0 | non-crit | 67,716 | 67,636 | -0.1% | PASS |
| mavrx_00 | non-crit | 48,292 | 47,956 | -0.7% | PASS |
| metal_ipi_task | non-crit | 3,540 | 3,532 | -0.2% | PASS |
| navigator | critical | 49,400 | 49,376 | -0.0% | PASS |
| openamp_init | non-crit | 3,440 | 3,460 | +0.6% | PASS |
| stack_mon | non-crit | 32,036 | 32,020 | -0.0% | PASS |
| uxrce_dds_clien | critical | 54,224 | 53,840 | -0.7% | PASS |
| wkr_hrt | critical | 32,048 | 32,124 | +0.2% | PASS |
| wq:INS0 | critical | 28,052 | 28,544 | +1.8% | PASS |
| wq:SPI0 | critical | 26,360 | 26,424 | +0.2% | PASS |
| wq:hp_default | critical | 26,404 | 26,980 | +2.2% | PASS |
| wq:lp_default | non-crit | 27,128 | 27,224 | +0.4% | PASS |
| wq:mag_bias | non-crit | 31,104 | 31,152 | +0.2% | PASS |
| wq:manager | non-crit | 49,988 | 50,044 | +0.1% | PASS |
| wq:nav_and_cont | critical | 26,576 | 26,680 | +0.4% | PASS |
| wq:rate_ctrl | critical | 14,636 | 25,984 | **+77.5%** | PASS |
| wq:ttyS4 | non-crit | 27,580 | 27,556 | -0.1% | PASS |
| wq:ttyS6 | non-crit | 27,504 | 27,464 | -0.1% | PASS |

(28/28 PASS; soak addendum §7.1: the -O2 per-task values re-read at soak END after
9 h 45 are byte-identical to these -O2 columns for every sampled task.)

Heap: telemetry boot probes on -O2 — free 8,382,736 → 8,134,144 after PX4 starter,
8,137,800 at param-worker init; **zero allocation-failure messages in either family's
captures** (the R1-restored `-fcheck-new` branches stayed silent, as expected).

## 6. The 115 explicit-`-O0` movers (R1 risk list)

ekf2 / control_allocator / platforms-common(uORB/WQ) / logger / uxrce — all covered
above: EKF2-fed topics (attitude/local_position) up ~10% with INS0/rate_ctrl stacks
flat-or-better; logger stream clean; uxrce error-free with LOWER ring peak. The
-O0→-O2 movers show no adverse behavior.

## 6b. Plan-row gaps — closed or waived (codex R3 round)

- **vehicle_imu / actuator_controls / actuator_outputs rates: WAIVED with evidence** —
  these uORB topics are NOT bridged in `dds_topics.yaml` (verified: no `/fmu/out/`
  entry; only `/fmu/in/vehicle_rates_setpoint` + `/fmu/in/actuator_motors` inputs
  exist), so no DDS-side rate exists to measure on ANY family. Substitutes:
  `sensor_combined` (the IMU pipeline output, 86→95 Hz) and the armed bench stream
  sessions (the actuator path is exercised only when armed).
- **OpenAMP latency (-O2-tele soak boot, journald precise timestamps):** remoteproc
  init → "RPC endpoint is ready" = **5.1 ms** (07:00:10.112697 → .117833); logger NS
  bind same millisecond. **DRIVER_OK latency: WAIVED-as-bounded** — the drone legacy
  path logs no separate DRIVER_OK observation line (that instrumentation is the WL
  [B2] recovery path; drone runs recovery OFF, W2 PR3), so DRIVER_OK cannot be timed
  separately with current logging; it is BOUNDED by the composite 5.1 ms
  (remoteproc-init → endpoint-ready encloses the DRIVER_OK wait). reset_epoch
  latency: **WAIVED — drone runs the LEGACY reset path (recovery capability OFF,
  W2 PR3)**; there is no epoch handshake to time on this product.
- **rpmsg no_buf/retry:** `[RPC][RESP]` telemetry reports `total_no_buf=0
  send_fail=0` whenever emitted (it emits only on slow/abnormal ops — silence
  otherwise IS the good case); uxrce client reports errors 0/0, RX drops 0.
- **logger ack-timeout count / p99 ack latency / ring high-water / dropped chunks:**
  ack-latency percentiles are NOT instrumented (no timestamped ack log) — substitute:
  0 ULog dropouts + acked close + total RPC bypass. Ring high-water + SHM
  dropped-counter + **explicit agent-restart-MID-STREAM (codex item 4)** are reported
  in the END-OF-SOAK stream session (§7.1).

## 7. Residuals / honest notes

1. **SOAK COMPLETE — checkpoint appended (§7.1). 9 h 45 min continuous (2.4× the 4 h
   bar)** on the telemetry -O2 artifact `da1ae15a`.

## 7.1 End-of-soak checkpoint (2026-06-11, 12:14:56 → ~22:00 host clock)

- **Artifact stamp (unchanged through the soak):** TYPE=RelWithDebInfo,
  SDRAM_SIZE=1,877,228, SDRAM_MD5=da1ae15a, PX4_FLAG_DIGEST=51be75d3…,
  TOP_FLAG_DIGEST=f2c1c929…, MANIFEST_MD5=c112064b…, GATE=pass (no override).
- **Uptime 9:44 monotonic** — zero CA55 reboots, zero CR8 resets, agent active the
  whole window; journal: 0 segfault/coredump/timeout; /fmu = 51.
- **uxrce transport after 9 h 44:** sent **1,860,652,609 B (1.86 GB)**, received
  60,640,590 B, RX ring drops = 0, peak = 3/16, session bound/initialized
  throughout. (The errors field of the final status line was cut mid-line by the
  RTT ring at capture; every complete sample including soak-start read errors=0/0,
  and the transport never rebound.)
- **Stack high-water last-snapshot == first-snapshot, byte-for-byte, per task**
  (IDLE 764, commander 50,376, logger 49,992, wq:rate_ctrl 25,984, wq:INS0
  28,544 …) — zero stack creep over 9 h 45.
- **Rates at soak end (window-200):** vehicle_status 1.889 Hz, vehicle_attitude
  96.7–97.5 Hz (2 runs), sensor_combined 94.6 Hz — inside the measured -O2 band.
- Heap: boot probes recorded at soak start (§5); end-of-soak journal had rotated
  (the known AI-log flood — documented limitation); 0 allocation-failure messages
  at any point. Boot RPC ops = 2412 recorded at soak start (journal rotated by end).

### End-of-soak STREAM session + RESTART-MID-LOG (codex items 2+4)

- New file on the arm edge: **sess335**; in-session 60 s `[RPC][TIME]` = **0 lines**
  (total RPC bypass); **ring occupancy high-water = 10,240 B of 262,112 (3.9%)**
  over 180 samples/90 s; SHM dropped = 0; active_fd = 69.
- **Agent restart MID-LOG (explicit):** at file size 20,244,675 B →
  `systemctl restart` → the SIGINT shutdown GRACEFULLY DRAINED the ring tail
  (+150,454 B) and closed the fd; file then static (delta 0 over 22 s, 0 RPC
  fallback lines — no silent path switch); rebind clean (SHM sanitized, stream
  endpoint recreated, post-restart SHM magic=0/afd=-1 until next registration);
  /fmu=51 after.
- **sess335 final: 421,598 msgs / 0 dropouts / pyulog CLEAN** — intact ACROSS the
  restart, including the drained tail.
- **Next arm edge (reboot): sess336 = 261,368 msgs / 0 dropouts / pyulog CLEAN** —
  new-file-on-next-arm OBSERVED on -O2 (mirrors the Debug-family G5g evidence).
- SD pattern REVERTED (`.preR3log2` consumed); post-revert boot: fw `da1ae15a`,
  agent active, /fmu=51, `commander arm` line GONE.

**R3 claim:** all codex checkpoint items delivered (with the two documented
journal-rotation limitations); the board remains on the -O2 telemetry artifact for
continued bench use. R4 (default flip + prepare_board default expectation update +
docs + owner confirmation window) is ready pending the codex R3-confirm verdict.
FIELD flights remain Debug-family until the OWNER flight gate.
2. PX4 `perf counter` output is not reachable on this target (no pxh shell) — covered
   by uORB rates + transport counters + stack/heap instead.
3. Debug-family heap boot probes were not re-captured (the RTT backlog rotates within
   seconds at boot); heap evidence is -O2-side + zero-alloc-failure both sides. The
   pool and its 8 MB sizing are family-independent.
4. The RTT reader consumes RdOff (debugger role) — it changes CR8-visible state
   (bench-only tooling; both families measured with the identical protocol).
5. OWNER flight gate remains MANDATORY before any field flight on -O2.
