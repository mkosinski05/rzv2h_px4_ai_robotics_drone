# Decision: CONFIG_RPMSG_LOGGER — agent-side logger fast-path (rev2, 2026-06-10)

> rev2: codex round-1 REQUEST-CHANGES incorporated (verdict: APPROVE the M0 -> B/A
> recommendation + reject C; tighten the record). Changes: precise current-split statement;
> fallback-clean claim scoped to agent-OFF only; mixed-path ordering elevated to a HARD B
> design requirement (latch-or-acked-flush); SHM coherency a first-class B gate; M0 respec'd
> on [RPC][TIME]; C steelmanned.

**Current split, stated precisely (codex finding 1):** the drone CR8 firmware defines
`CONFIG_RPMSG_LOGGER=1` in its CMake (added in layout Phase E1 to preserve prior behavior),
so CR8 creates and NS-announces `rpmsg-logger-0` (vdev1). The gap is AGENT-SIDE ONLY:
`bridge/agent/cmake/preset-drone.cmake` does not define it, so
`CUSTOM_AGENT_HAS_RPMSG_LOGGER=0` and every production agent built from the platform tree
(both boards, since the agent unification/#4) compiles the fast-path out. The channel is
unbound. This doc decides what to do about it.

## 1. Measured facts (2026-06-10, repo + board evidence)

- **The logger channel is NOT debug printf — it is the ADR-0006 .ulog fast-path.**
  `drone src/rpc/remote_storage_rpc.c` registers PX4-logger fds (`logger_fd_register`,
  write-intent opens) and, when the stream is up, routes their writes as fire-and-forget
  `LOG_STREAM_MSG_WRITE` chunks (488 B) over `rpmsg_ept_logger` instead of synchronous RPC;
  the agent (gated code, `custom_agent.cpp` under `CUSTOM_AGENT_HAS_RPMSG_LOGGER`) buffers
  them in the SDRAM stream region (`RZV_SDRAM_LOGGER_SHM_ADDR 0x41740000`, 2×256 KB minus
  ctrl) and drains to the SD card fd.
- **There is a clean fallback, and it is what runs in production today — but the cleanliness
  is CONDITIONAL on the agent staying OFF (codex finding 2):**
  `logger_stream_ready()` requires `rpmsg_ept_logger.dest_addr != RPMSG_ADDR_ANY`, which
  only happens if the CA55 side binds the endpoint. Agent logger-OFF → never bound → every
  `.ulog` write takes the SYNCHRONOUS RPC path (cat=2). This is exactly what the Phase-E/.W2
  board gates measured (boot RPC ops 2412, all ok=1) — **logging is functionally correct
  today**, just not on the designed path.
  Once the agent binds (option B), the CR8 code DELIBERATELY lets an fd opened before
  stream-readiness switch from RPC to stream mid-session (`remote_storage_rpc.c:441`) — a
  MIXED-PATH file. And the close sequence has no cross-endpoint ordering proof: CR8 sends
  `LOG_STREAM_MSG_FLUSH` with `rpmsg_trysend` (no ack), waits a FIXED `vTaskDelay(5 ms)`
  (`remote_storage_rpc.c:270`), then issues RPC `FS_CLOSE` on the OTHER endpoint. If the
  agent's drain lags >5 ms, buffered tail data can be written after close or lost.
- Cost of the fallback: every log write is a blocking RPC round-trip on vdev0, serialized by
  `g_openamp_transport_lock` against param/file I/O and exposed to the 5 s RPC timeout;
  vdev1 + the SHM stream region are dead weight. The agent's own `[RPC][RESP]` stats lines
  (send_us / peak_send_us / no_buf_retries) make this load measurable from the journal with
  NO code change.
- WL: no logger anywhere (cfg branch off, no CR8 writer) — unaffected by any option below.
- Post-Phase-E enabling became MECHANICALLY trivial: the agent build already compiles
  against the platform cfg superset, and `rzv_sdram_layout.h` now lives in
  `bridge/openamp/` which is already on the agent `-I` (`../openamp`) — the old "product
  must inject its src/soc_platform into the agent -I" hack is gone.

## 2. Options

**A — Status quo, documented (no change).** Logging stays on sync RPC. Zero risk; ADR-0006
remains unimplemented in production; flight logging shares the RPC channel with params/files.

**B — Re-enable the fast-path (drone agent only).** CR8 side needs NOTHING to bind
(endpoint + stream code already live, NS-announce already sent).
**Mechanism correction (codex round-2):** the gate is decided in `custom_agent.cpp` via
`CUSTOM_AGENT_HAS_RPMSG_LOGGER`, and `custom_agent.cpp` is compiled into the
**CustomXRCEAgent EXECUTABLE** — NOT into CustomXRCEAgent_core or agent_plugin_drone.
Plugin PRIVATE defs do not reach it and `RZV2H_CORE_COMPILE_DEFS` applies only to the core
lib. B must apply `CONFIG_RPMSG_LOGGER=1` to the executable target / the custom_agent.cpp
TU (plus any core/plugin TUs that genuinely need it), and add a gate proving
`CUSTOM_AGENT_HAS_RPMSG_LOGGER=1` + the rpmsg-logger bind code PRESENT in the drone agent
binary and ABSENT in the WL agent (preprocess or nm/strings check).
B is NOT a one-line change, because of two HARD design requirements (codex findings 3+4):
- **(B-req-1) Mixed-path ordering blocked or proven.** Either LATCH the transport per fd at
  open time (an fd that started on RPC stays on RPC for its lifetime — kills the mid-session
  switch at :441), or replace the fire-and-forget FLUSH + fixed 5 ms wait with an
  ACKNOWLEDGED stream-flush handshake completed BEFORE the RPC `FS_CLOSE`. One of the two is
  mandatory; "5 ms is probably enough" is not accepted.
- **(B-req-2) SHM coherency proven, not assumed.** `RZV_SDRAM_LOGGER_SHM_ADDR 0x41740000`
  sits in CR8 core0's CACHEABLE MPU region 10; CR8 does explicit dcache maintenance, the
  agent maps `/dev/mem` (O_SYNC) and reads volatile. B must include evidence that the CA55
  mapping is non-cacheable/coherent on this kernel AND a checksum/pattern stress test across
  the FULL ring (wrap-around included).
Plus the standing risks: this agent code path has NEVER run with the platform agent (it last
ran in the lost in-repo agent); drain thread starvation under DDS load. Flight-critical
logging change → full design → codex → board campaign:
`.ulg` parse + content integrity, zero `dropped_bytes`, stream-vs-RPC TRANSITION test,
logging under simultaneous param/file load, agent restart MID-logging, stream-down fallback
re-proof, close/fsync tail correctness, SHM coherency stress, one real .141 session.

**C — Strip the logger from drone CR8 too.** Remove `CONFIG_RPMSG_LOGGER=1` from the drone
CMake (Phase E added it to preserve behavior). Steelman (codex finding 6): it removes dead
endpoint code from flight firmware, drops the extra NS announcements, and retires an unused
SHM path — dead code in flight firmware IS a real (small) risk surface. Still REJECTED: it
touches flight firmware for negative option value (makes B strictly harder later), and no
board log has ever attributed a failure to the dormant endpoint. Reopen only if M0 or board
evidence shows the dormant endpoint itself causing measurable harm.

## 3. Recommendation

**M0 first (measure, no code change). M0 is a TRIGGER for B, never a safety proof of B
(codex finding 5)** — B's correctness comes only from B-req-1/2 + the board campaign.
Measurement spec (rev2): use **`[RPC][TIME]`** lines (px4_openamp_rpc_server.cpp:2109 — logs
EVERY FS op with total_us/ok/peak), NOT `[RPC][RESP]` (RESP is emitted only for slow/no-buf
cases and undercounts). During a realistic bench logging session on .141 collect: FS_WRITE /
FS_FSYNC / FS_CLOSE rates (ops/s), `total_us` distribution + `peak_total_us`, CR8-side
`[RPC][WAIT]` occurrences, `no_buf_retries`, and PX4-side `ulog_message_dropout` count from
the recorded `.ulg`. Two outcomes:
- **Pressure visible** (dropouts > 0, peak_total_us spikes / [RPC][WAIT] during logging,
  no_buf retries) → execute **B** as its own gated workstream (design doc satisfying
  B-req-1/2 + codex + the full board campaign above). B restores the designed architecture
  and takes log traffic off the RPC channel before field flights.
- **No pressure** → adopt **A** formally (document in ADR-0006 as "fallback accepted in
  production"), keep B in the backlog gated on a future trigger (e.g. higher-rate logging,
  mavlink console streaming). Either way **reject C** (firmware churn, negative option value).

Owner action: run M0 next time .141 does a logging session; the decision then makes itself.

## 4. M0 — offline half EXECUTED (2026-06-10, read-only, .141)

Parsed existing `.ulg` sessions from the board SD (written via the RPC fallback path;
ULog `O` dropout messages = data lost while the PX4 logger writer was blocked):

| session | size | messages | dropouts | total dropout | max dropout |
|---|---|---|---|---|---|
| sess325 | 1.9 MB | 39,740 | 18 | 895 ms | 154 ms |
| **sess326** | **54 MB (long/real session)** | **1,112,652** | **1,121** | **41,953 ms (~42 s)** | **458 ms** |
| sess327 | 0.9 MB | 18,053 | 11 | 569 ms | 189 ms |
| sess328 | 2.5 MB | 50,908 | 22 | 965 ms | 167 ms |

**The "pressure visible" trigger is MET, decisively**: every sampled session drops data;
the one long session lost ~42 s of log. Honest caveat: dropouts alone do not partition
blame between raw SD latency and the RPC path's added blocking round-trips (shared
`g_openamp_transport_lock`, 5 s timeout exposure) — the live half of M0 (`[RPC][TIME]`
capture during a logging session) refines attribution. But ADR-0006's fast-path exists
precisely to take this writer off the blocking path, and the trigger condition (dropouts >
0) is exceeded by three orders of magnitude in the long session.

**Live-capture protocol note (learned the hard way):** journald on .141 is flooded by the
AI `[PERF]`/`[AI]` per-frame lines and rotates the boot-time RPC burst out within minutes —
after-the-fact `journalctl` analysis is impossible. M0-live must run
`journalctl -u custom_xrce_agent -f | grep --line-buffered '\[RPC\]\[TIME\]' > capture.log`
DURING the session. (`[RPC][TIME]` emits for every FS op — gate condition
`cat==FS || !ok || total_us>=50ms` at px4_openamp_rpc_server.cpp:2107.)

**Consequence:** option **B is justified** and should be scheduled as its own gated
workstream (B-req-1 latch/acked-flush + B-req-2 SHM coherency + the full board campaign),
ordered AFTER layout Phase F per the codex execution-order ruling.

## 5. ENABLED — merge accepted WITH TRACKED RESIDUALS (2026-06-11, codex verdict)

> Codex residual-confirm verdict: **APPROVE-MERGE-ENABLE** — explicitly NOT a "full L4
> closure". The stream path is proven for drone bench/normal logging; the enable merges
> with deliberate, tracked residuals and a hard gate before lidar/high-rate reliance.

The drone preset now sets `RZV2H_AGENT_EXE_COMPILE_DEFS CONFIG_RPMSG_LOGGER=1`
(`ca55/agent/cmake/preset-drone.cmake`, this commit). WL preset unchanged (agent OFF,
nm-parity proven).

### M0-live formal table — RPC fallback vs STREAM (same board .141, same FW c2c7fa37)

| metric | RPC fallback (M0 baseline, 60 s in-session) | STREAM (sess331) |
|---|---|---|
| FS ops during logging | 9,798 (163/s, 99.4% WRITE) | **3 (delta 0 — 60 s [RPC][TIME] EMPTY)** |
| RPC write latency | p50=127 µs p90=280 µs p99=2.7 ms max=59.7 ms | n/a (bypassed) |
| .ulg session | 18.9 MB / 417 k msgs | 18.9 MB / 385 k msgs |
| ULog dropouts | 4 (max 55 ms) | **0** |
| ring wraps | n/a | ~72 (pyulog structurally clean end-to-end) |
| close semantics | RPC close | **acked close** (fd closed, SHM released: afd=-1, head==tail) |
| historical pressure (sess326, 54 MB long session, RPC path) | 1,121 dropouts / ~42 s lost | — |

Campaign extras: G5g restart-mid-log (old file intact 104 k msgs/0 dropout/clean;
new file on next ARM EDGE — codex-accepted `while_armed` semantics). **G5g
"next-session new file" CONFIRMED OBSERVED (2026-06-11, post-merge, board SD
re-parse):** sess332 = 104,632 msgs / 0 dropouts / pyulog CLEAN (= the
restart-interrupted file, exact match) and **sess333 = 210,827 msgs / pyulog CLEAN =
the NEW file created at the next arm edge after the restart** — observed, not
inferred; the codex-optional arm smoke is unnecessary. sess333 carries one 6.3 s
ULog dropout consistent with the in-session chaos/soak-restart events of the campaign
tail (SIGSTOP-8s agent freeze / agent restarts): the PRODUCER-side dropout mechanism
is visibly working (no silent corruption — file parses clean). SIGSTOP-8s chaos
(ring 9.5 KB buffered, drained, 0 crash), G5j WL .140 unaffected, G5m cross-version
fail-closed bind proven at L2. Bind-complete ping fix `4f0cc31` board-proven (without
it every fd latched RPC — chicken-and-egg dest_addr).

### Tracked residuals (NOT covered — do not claim otherwise)

| id | residual | deferral condition (codex) |
|---|---|---|
| G5k | FSYNC_ACK **timeout** path never forced (fsync always acked in time) | Track until forced via ack-drop injection, high drain throttle, or higher log rate. Do NOT claim fsync-timeout path board-proven. |
| G5l | **REAL ring-full backpressure** never reached (drain 128 KB/chunk ≫ input 69 KB/s) | **HARD GATE: before lidar/high-rate logging, field reliance on dropout/backpressure semantics, or raising log topic volume — force real ring-full and prove: no crash, no negative-write/termination, producer-side dropout visible, drain recovery, pyulog clean.** |
| G5e | LCG-pattern stress replaced by ULog-structural 72-wrap evidence | Accepted for normal logger integrity (production-path, stronger than synthetic); does NOT prove forced ring-full behavior (see G5l). |
| — | SIGSTOP-boot write-rate anomaly (~1.2 KB/s vs 69 KB/s typical) | Open observation, unexplained. |

Rollback: agent OFF (preset revert) → CR8 latches every fd to the RPC fallback (the
pre-L4 production behavior, still board-validated); SD etc/ test config already
reverted (`.preL4` backups on SD).
