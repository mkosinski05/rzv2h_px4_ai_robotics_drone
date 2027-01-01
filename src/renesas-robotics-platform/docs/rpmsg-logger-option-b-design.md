# rpmsg-logger option B — re-enable the .ulog fast-path (design rev5, 2026-06-10)

> **rev5: codex round-4 = REQUEST-CHANGES — P1-a closed; P1-b had a missing constraint
> that could CORRUPT the .ulg.** The round-4 D2.4 shape ("route fsync failure through the
> same path as a write failure") would let the existing retry-once logic
> (`log_writer_file.cpp:459-466`: on `written < 0`, call `write_to_file()` AGAIN with the
> SAME `read_ptr`/`available`) re-write bytes that the first `::write` had ALREADY
> ACCEPTED → duplicated data in the .ulg. D2.4 now explicitly SPLITS the two failures:
> write-failure keeps the existing retry-once path; write-success-then-fsync-failure
> must consume the accepted bytes (mark_read), NEVER re-enter write_to_file with the
> same buffer, optionally retry the fsync ITSELF once, then go terminal
> (`_had_write_error` + close/new-file). G3/G5k gain the no-duplicate-write proofs.
> Also corrected refs: producer notify = `logger.cpp:926`, `notify()` =
> `pthread_cond_broadcast` (`log_writer_file.h:101-104`); `logger.cpp:1295` is
> write_message/dropout accounting (rev4 mis-cited it as the notify).

> **rev4: codex round-3 = REQUEST-CHANGES on the full design (2 false claims, both
> verified true) + EXPLICIT APPROVE for PR-L1 to start (ABI header, inert).**
> (P1-a) rev3 §8.1 said zero-progress makes the writer thread "immediately re-attempt"
> — FALSE: after `written >= 0` → `mark_read()` → `--i`, the loop reaches
> `pthread_cond_wait(&_cv)` (`log_writer_file.cpp:533-541`) and retries only on the
> NEXT producer `notify()` (regular during active logging — `logger.cpp:926`; the
> stop/close path bypasses the wait to drain). D2.5 wording fixed; G5l gains
> post-release-recovery asserts.
> (P1-b) rev3 claimed "PX4 logger's fsync caller sees the durability failure" — FALSE:
> `LogFileBuffer::fsync()` is `void` and DISCARDS `::fsync(_fd)`'s result
> (`log_writer_file.cpp:742-749`), and `write_to_file()` returns only the write result
> (`:788-793`), even though the board layer correctly produces `-1`+`errno`
> (`remote_storage.cpp:483`). D2.4 now includes a small PX4-fork patch: `fsync()`
> returns `int`, both call sites (`write_to_file` `call_fsync` branch + the periodic
> `buffer.fsync()` branch `:505`) treat failure as a visible durability error
> (`_had_write_error` + the existing close/new-file path). G5k now injects an
> FSYNC_ACK timeout (via the drain-throttle knob) and asserts PX4 SEES it.
> Knob accepted for production binary: default off, value LOGGED + CLAMPED at startup.

> **rev3: codex round-2 REQUEST-CHANGES incorporated — the single remaining blocker was
> D2.5.** Codex was right: rev2's claim "-EAGAIN → PX4 dropout accounting" was FALSE.
> Verified on the fork: `LogWriterFile` treats `written < 0` as a FATAL backend error
> (retry once after 10 ms, then `_had_write_error=true`, `_should_run=false`,
> `close_file()` + `reset()` — `log_writer_file.cpp:461-501`); dropout accounting lives
> on the PRODUCER side (logger.cpp / write_message when the PX4 writer ring fills), a
> different layer. D2.5 is REDESIGNED as **short-positive-write backpressure** (codex
> option 1, NO PX4 patch needed): ring-full never returns negative; unread bytes stay in
> the PX4 writer ring whose natural fill produces the dropout accounting. Verified
> enablers: `write_to_file` is a single raw `::write()` (`log_writer_file.cpp:765`);
> `written >= 0` (incl. 0 and short) only does `mark_read(written)` (`:471-473`) — no
> error path; the POSIX errno boundary ALREADY exists for the logger's write path
> (`px4_rzv_remote_write`, `remote_storage.cpp:419-422` converts negative-errno →
> `-1`+`errno`; the logger's `::write` binds the strong `write()` at `:662`). G3/G5l
> re-specified; deterministic drain-throttle knob added.

> Successor to `docs/rpmsg-logger-enable-decision.md` (rev2, codex-approved as decision
> record). The trigger is MET (sess326: 1,121 dropouts / ~42 s lost in one long session);
> this doc is the EXECUTION design that must satisfy B-req-1 (mixed-path ordering) and
> B-req-2 (SHM coherency) plus everything found while writing it. Flight-critical logging
> change → codex round on THIS doc before any code lands.
>
> **rev2: codex round-1 REQUEST-CHANGES incorporated (all 5 blockers verified correct).**
> (1) the rev1 MPU alignment claim was WRONG — `0x41740000 % 0x80000 == 0x40000`, only
> 256 KB-aligned → D3 now uses TWO 256 KB regions (11+12) mapping 1:1 onto the 2 streams;
> (2) rev1's "agent sanitize is deployment-order safe" was FALSE (old CR8 re-creates
> `active_fd` in the sanitized SHM) → D4 now adds a fail-closed capability handshake via a
> service-name bump (`rpmsg-logger-1`); (3) FLUSH_ACK final timeout now returns **-EIO**
> (visible) after the cleanup FS_CLOSE; (4) fsync is NO LONGER a stream no-op — new
> FSYNC/FSYNC_ACK drain+fdatasync handshake; (5) ring-full no longer silently succeeds
> ~~(rev2: -EAGAIN)~~ → **superseded by rev3: short-positive-write backpressure** (the
> rev2 -EAGAIN form was codex round-2's remaining blocker — see the rev3 note above).
> D1/D5/G1/G4 approved as-is; L1 approved conditional on object-parity.

## 0. Scope

Enable the ADR-0006 logger fast-path in the **drone agent only**: PX4 `.ulg` writes leave
the synchronous RPC channel (vdev0, `g_openamp_transport_lock`, 5 s timeout exposure) and
move to the dedicated vdev1 stream (service renamed `rpmsg-logger-1` in D4 — protocol v1
with ACKs — + SDRAM ring @ `0x41740000`).
WL: zero behavior change (gate-proven). CR8 drone firmware: changes required (the current
CR8 stream code has correctness bugs that only matter once the agent binds — see §2).

## 1. Verified current state (file:line, 2026-06-10, drone repo @fc46acf / platform @bb33f86)

**Agent (platform `ca55/agent/core/custom_agent.cpp` — TU of the CustomXRCEAgent
EXECUTABLE, target has exactly this one source, `ca55/agent/CMakeLists.txt:185`):**
- `:61` `#ifdef CFG_RPMSG_SVC_NAME2` → `CUSTOM_AGENT_HAS_RPMSG_LOGGER 1`; the cfg macro
  comes from `cr8/openamp/OpenAMP_RPMsg_cfg.h:80` behind `CONFIG_RPMSG_LOGGER`. No
  production agent defines it → fast-path compiled out everywhere today.
- Preset is included at `CMakeLists.txt:142` BEFORE `add_executable` (`:185`) → the preset
  cannot `target_compile_definitions(CustomXRCEAgent …)` directly; must use the
  variable-then-apply pattern that `RZV2H_CORE_COMPILE_DEFS` already uses (`:168`).
- mmap: `/dev/mem` `O_RDWR|O_SYNC`, `MAP_SHARED` @ `RZV_SDRAM_LOGGER_SHM_ADDR` (`:261-263`).
- Drain: flush thread every 100 ms (`LOG_FLUSH_INTERVAL_MS :158`) + KICK-triggered cond
  signal; `process_shm_stream_sync` writes `ctrl->data[tail..head)` to `ctrl->active_fd`
  and advances `ctrl->tail` (`:601-642`).
- FLUSH is handled **synchronously inside the rpmsg RX callback** (`rpmsg_logger_cb
  :695-700`): drain-to-current-head, then `ctrl->active_fd = -1`. No reply is sent.
- Bind/unbind `:707-760`: ept created on NS announce, flush thread started on first bind;
  **no SHM sanitize anywhere** (mmap'd region trusted as-is across agent restarts).

**CR8 (drone repo `src/rpc/remote_storage_rpc.c`, `src/runtime/main_task_entry.c`):**
- fd latching table `s_logger_fds[4]` (`:56-119`); registered at open for `*.ulg` opened
  with write intent **even when the stream is not ready** (`:440-444` — the deliberate
  mid-session RPC→stream switch codex flagged).
- Routing: `rzv_remote_fs_write_impl :503` → `rzv_logger_stream_write` when
  `is_logger_fd(fd) && logger_stream_ready()` (ready = `dest_addr != RPMSG_ADDR_ANY`,
  `:122-126`). `fsync :652` is a deliberate no-op for stream fds.
- Ring write `:203-255`: `dcache_invalidate_range(ctrl,32)` → read head/tail → free-space
  check (drops with `dropped_bytes +=` when full) → memcpy + `dcache_clean_range(data)` →
  `ctrl->head = …` → `dcache_clean_range(ctrl,32)` → KICK every ≥16 KB
  (`rpmsg_trysend` under `px4_openamp_transport_lock`).
- Close `:572-583`: if stream-ready → `rzv_logger_stream_flush(fd)` =
  **`rpmsg_trysend(FLUSH)` + fixed `vTaskDelay(5 ms)`** (`:257-271`), then unregister, then
  RPC `FS_CLOSE` on the OTHER endpoint (vdev0). This is the B-req-1 hazard.
- Reconnect (`main_task_entry.c:552` `cleanup_openamp_transport`, watchdog on DRIVER_OK
  drop): destroys + memsets `rpmsg_ept_logger` (→ stream_ready false while down), re-creates
  + re-announces on reconnect. **It does NOT clear `s_logger_fds` nor the SHM
  `active_fd`s.**

**SHM + MPU:**
- Layout (`cr8/openamp/rzv_sdram_layout.h:35-41`): `0x41740000`, 512 KB total, 2 streams ×
  256 KB; per-stream ctrl block = **32 bytes** (`magic, buffer_size, head, tail,
  dropped_bytes, active_fd, reserved[2]`), data = 256 KB − 32.
- `struct log_stream_hdr` (8 B wire msg) and `struct logger_shm_ctrl` are **duplicated**
  by hand in `remote_storage_rpc.c:49/:137` and `custom_agent.cpp:121` — no shared header;
  only the SIZE is asserted against `rzv_sdram_layout.h`, not the field layout.
- MPU (`cr8/runtime/mpu_region_table.c`, core0): region 10 = `0x41000000`/8 MB
  **NORMAL outer-noncache INNER-CACHEABLE** — covers the logger SHM. CR8 compensates with
  the explicit dcache ops above. **Regions 11–15 are free** ("No use" entries). Cortex-R
  higher region number takes priority on overlap.
- Agent side mapping: `/dev/mem` + `O_SYNC` on this kernel/arm64 → expected
  non-cacheable (Device-nGnRnE for !pfn_valid reserved mem) but **unverified** — B-req-2
  demands evidence, and Device memory makes UNALIGNED loads fault on arm64 (relevant: the
  drain does `::write(fd, &ctrl->data[tail], chunk)` and tail offsets are only
  8-aligned for whole 488 B chunks; the ring-WRAP split produces arbitrary alignment).

## 2. Hazard inventory (B-req-1/2 from codex + new findings H1–H3)

- **H-FLUSH (B-req-1, known):** fire-and-forget FLUSH + fixed 5 ms, then FS_CLOSE on the
  other endpoint. If the agent's RX thread lags >5 ms (DDS load), FS_CLOSE wins the race:
  tail data lost, or drained into a CLOSED (and possibly re-used) fd.
- **H1 — single-cacheline ctrl (NEW, found in review):** `head` (CR8-written), `tail`
  (CA55-written) and `active_fd` (written by BOTH: CR8 allocates, CA55 releases) share the
  ONE 32-byte ctrl line. CR8's line-granular `dcache_clean_range(ctrl,32)` writes back the
  whole line: if CA55 updated `tail` (or released `active_fd`) in DRAM after CR8's last
  invalidate, the clean **clobbers it with the stale cached value**. Consequences: tail
  regression → the agent re-drains bytes it already wrote = **duplicated bytes inside the
  .ulg** (silent corruption, ULog parsers won't always flag it); or a released stream
  reverting to active. This is unfixable by maintenance discipline alone — two writers on
  one cacheable line where one side caches; it needs either a non-cacheable mapping on CR8
  or a line-split + single-writer-per-line ABI.
- **H2 — stale reads in `get_shm_stream` (NEW):** `:180-200` reads `magic`/`active_fd`
  with NO invalidate → stale allocation decisions (e.g. failing to reuse a stream CA55
  already released, or matching a stale fd).
- **H3 — stale fd latching across agent restart (NEW, worst found):** agent restart
  invalidates every CA55 fd number, but CR8 keeps `s_logger_fds` and SHM `active_fd`
  across its reconnect path, and the agent never sanitizes the SHM on bind. Two concrete
  failure modes once the fast-path is live:
  (a) the NEW agent's flush thread sees a persisted `active_fd = N` and `::write()`s log
  bytes into whatever fd N is **in the new process** (could be a V4L2 device, a socket, …);
  (b) the new agent's RPC server hands fd N out for an UNRELATED `open()` (params, mission)
  while CR8 still has N latched → `is_logger_fd(N)` true → that file's writes silently
  reroute onto the logger stream (wrong durability semantics, interleaved into another
  drain target).
- **H-COHERENCY (B-req-2, known, sharpened):** the CA55 `/dev/mem O_SYNC` mapping
  attribute is asserted nowhere; if it ever maps cacheable the whole protocol breaks, and
  if it maps Device-nGnRnE the ring-wrap unaligned reads are a fault risk. Evidence + a
  full-ring (wrap-inclusive, alignment-varying) checksum stress is mandatory.
- **H-FSYNC (codex round-1 blocker 4):** `rzv_remote_fs_fsync_impl :652` returns 0
  immediately for stream fds, and the agent drain only `::write()`s — it never
  fsync/fdatasyncs. PX4 logger calls fsync periodically precisely to bound data loss;
  the stream path silently WEAKENS durability vs the RPC fallback (where FS_FSYNC really
  reached the SD). Silent success is not acceptable.
- **H-FULL (codex round-1 blocker 5):** ring-full currently does
  `dropped_bytes += buflen; return buflen` (`remote_storage_rpc.c:215-219`) — PX4 believes the write
  SUCCEEDED, so the ULog stream may carry no dropout record for the lost bytes. Silent
  data loss; must become visible backpressure.

## 3. Design

### D1 — Enable mechanism (agent, codex round-2 correction honored)
- `preset-drone.cmake`: `set(RZV2H_AGENT_EXE_COMPILE_DEFS CONFIG_RPMSG_LOGGER=1)` (new
  variable; preset runs before the target exists).
- `ca55/agent/CMakeLists.txt` (after `add_executable`, mirroring `:168`):
  `if(DEFINED RZV2H_AGENT_EXE_COMPILE_DEFS) target_compile_definitions(CustomXRCEAgent
  PRIVATE ${RZV2H_AGENT_EXE_COMPILE_DEFS})`.
- WL preset: variable left unset → WL agent byte-path unchanged (gate G2).
- NOTE: the define applies to the executable TU only (`custom_agent.cpp` is the single
  gate TU per codex round-2). If any core/plugin TU later needs it, it must be added
  EXPLICITLY there — the gate G1 preprocessor probe pins where the macro is visible.

### D2 — B-req-1: latch AND acked flush (both, not either)
The two halves fix different races; we propose both:
1. **Latch transport per fd at open.** `logger_fd_register` records the routing decision
   at registration time: fd opened while `logger_stream_ready()` → STREAM for life; fd
   opened while not ready → RPC for life (kills the `:441` mid-session switch). Stream
   death mid-fd (agent restart): the fd is already invalid CA55-side; PX4 logger sees
   write errors → closes/reopens → the new fd latches fresh. No silent transport change
   on a live fd, ever.
2. **Acknowledged flush before FS_CLOSE — visible failure (codex r1 blocker 3).** New
   wire msg `LOG_STREAM_MSG_FLUSH_ACK (0x04)`. Agent: `rpmsg_logger_cb` already drains
   synchronously on FLUSH; rev2 adds `fdatasync(fd)` after the drain, then replies
   FLUSH_ACK(ca55_fd) on the same ept. CR8: `rzv_logger_stream_flush` becomes send-FLUSH →
   block on a per-call binary semaphore (xSemaphoreTake, timeout **500 ms**, ONE retry)
   signaled by the logger-ept RX handler matching ca55_fd; only then proceed to FS_CLOSE.
   **On final timeout: still issue RPC FS_CLOSE (CA55-side fd cleanup) but the close
   RETURNS -EIO to PX4** — "file tail suspect" must be visible to the caller, never
   reported as success. Journal/RTT both log `[LOGSTREAM] flush-ack timeout fd=%d`.
   NOTE: CR8's logger ept RX callback is currently a no-op discard stub
   (`px4_logger_rpmsg_recv_callback`, `main_task_entry.c:155-159`) — the ACK handler
   replaces that stub (parse `log_stream_hdr`, give the flush/fsync semaphore on
   matching msg_type + `ca55_fd`).
3. **Ownership simplification (enables H1 fix and removes the dual-writer field):** CA55
   STOPS writing `active_fd`. Release becomes ACK-driven: on FLUSH the agent drains and
   replies ACK only; CR8, after receiving the ACK (or timing out), clears `active_fd = -1`
   itself. Result: every ctrl field except `tail` is single-writer = CR8.
4. **fsync backed by a drain+fdatasync handshake (codex r1 blocker 4 — H-FSYNC; r3
   correction P1-b).** New wire msgs `LOG_STREAM_MSG_FSYNC (0x05)` /
   `LOG_STREAM_MSG_FSYNC_ACK (0x06)`. `rzv_remote_fs_fsync_impl` for a stream fd sends
   FSYNC and blocks on the same bounded-semaphore pattern (500 ms × 2); the agent
   drains the stream for that fd, calls `fdatasync(fd)`, replies FSYNC_ACK. Return 0
   only on ACK; on final timeout return **-EIO** (the board layer already converts to
   POSIX `-1`+`errno`, `remote_storage.cpp:483`).
   **PX4-fork patch REQUIRED for visibility (codex r3: without it the error is
   swallowed):** `LogFileBuffer::fsync()` currently returns `void` and discards
   `::fsync(_fd)`'s result (`log_writer_file.cpp:742-749`); `write_to_file()` returns
   only the write result (`:788-793`).
   **Patch shape (rev5, per codex r4 — write-failure and post-write-fsync-failure MUST
   be split; reusing the write-retry path would DUPLICATE already-accepted bytes):**
   - `fsync()` → `int` (returns the `::fsync(_fd)` result).
   - `write_to_file()` does NOT fold the fsync result into its return value. It keeps
     returning the WRITE result; the fsync outcome is reported out-of-band via a
     **call-local `bool *fsync_failed` out-param (or small return struct) — NOT a
     persistent member flag** (codex r5: a member flag would need an extra
     reset-per-call proof against stale-failure leaks into the next write).
   - Caller logic (`:459-471` region): IF `written < 0` → existing retry-once
     write-failure path, unchanged. IF `written >= 0` → `mark_read(written)` FIRST
     (accepted bytes are CONSUMED, exactly once); then, if the fsync side failed:
     optionally retry the fsync ITSELF once (never the write), and on persistent
     failure `PX4_ERR` + `_had_write_error.store(true)` + the existing close/new-file
     terminal path. **A successful write followed by a failed fsync can NEVER re-enter
     `write_to_file()` with the same `read_ptr`/`available`.**
   - The writer loop's periodic `buffer.fsync()` branch (`:505`) has no write to
     confuse — on failure it goes straight to the same terminal path.
   Terminal outcome matches a write failure (visible error + fresh file, the G5g/G5d
   bar); only the RETRY semantics differ, by design.
   The fsync wait runs on the PX4 logger writer task — NOT under
   `g_openamp_transport_lock` — so params/file RPC traffic is unaffected.
5. **Ring-full = SHORT-POSITIVE-WRITE backpressure, never negative, never silent
   (codex r1 blocker 5 → re-designed per codex r2; H-FULL).** rev2's -EAGAIN design was
   WRONG: `LogWriterFile` treats a negative backend write as fatal (retry once →
   `_had_write_error` → stop + `close_file()` + `reset()`, `log_writer_file.cpp:461-501`)
   — it would KILL the log session, not create a dropout. Dropout accounting is
   producer-side (PX4 writer ring fill → `write_message` −1 → `write_dropouts` + ULog
   'O' records, `logger.cpp:257/915/1031`) — the SAME mechanism M0 measured on the slow
   RPC backend. rev3 design, exploiting that `write_to_file` is one raw `::write()`
   (`:765`) and `written >= 0` only does `mark_read(written)` (`:471-473`):
   - Replace the silent-drop (`remote_storage_rpc.c:215-219`) with: write
     `min(free_space, buflen)` bytes and **return the count (short write, ≥ 0)**.
   - If `free_space == 0`: bounded wait for drain progress (poll `tail`,
     `vTaskDelay(1 ms)` steps, budget **20 ms** — starting parameter per codex r2) →
     write whatever space appeared; if still zero after the budget, **return 0**.
   - **The ring-full path NEVER returns a negative value.** Backpressure semantics
     (corrected per codex r3 — the REAL writer-loop shape): on `written >= 0` the
     backend thread `mark_read(written)`s, finishes the buffer pass (`--i`), and then
     blocks in `pthread_cond_wait(&_cv)` (`log_writer_file.cpp:533-541`) — a
     zero-progress attempt DEFERS the retry to the NEXT producer `notify()`
     (`logger.cpp:926`; notify() = pthread_cond_broadcast, log_writer_file.h:101-104), which arrives at message rate during active logging, NOT an
     immediate tight re-attempt. The stop/close path (`_should_run == false`) bypasses
     the cond-wait and keeps draining until empty, so close always flushes the PX4-ring
     remainder (paced by the in-shim bounded wait per attempt). Under sustained
     overload the PX4 ring fills and the PRODUCER records dropouts — controlled,
     visible, parseable, session stays alive.
   - Negative returns are reserved for REAL fatal errors only — e.g. a latched-stream fd
     whose stream is dead (agent restarted): return `-EIO` → PX4's fatal path closes the
     file and the logger opens a new one — which is exactly the G5g acceptance bar
     (visible error + new file), since that fd is unrecoverable anyway.
   - **errno/POSIX boundary (codex r2 syscall-semantics fix), verified:** the logger's
     `::write` binds the strong `write()` (`remote_storage.cpp:662`) → `px4_write` →
     `px4_rzv_remote_write`, which ALREADY converts internal negative-errno returns to
     POSIX `-1` + `errno` (`remote_storage.cpp:419-422`). The newlib `_write` px4-fd
     branch (`cr8/runtime/syscalls.c`, currently `return (int)px4_write(...)` raw) is NOT
     on the logger path but gets the same `if (r<0){errno=-r; return -1;}` conversion for
     end-to-end consistency (gated in G3).
   - `dropped_bytes` stays as a diagnostic counter; it increments only when the bounded
     wait expires with zero progress (i.e. together with a visible 0-return), never as
     silent success.

### D3 — B-req-2: make the SHM non-cacheable on CR8 (primary), drop the maintenance
**rev2 correction (codex r1 blocker 1): `0x41740000` is only 256 KB-aligned
(`% 0x80000 == 0x40000`) — a single 512 KB region is INVALID there.**
**Primary: TWO new MPU regions 11 + 12** (slots 11–15 free, verified): region 11 = base
`0x41740000`, 256 KB; region 12 = base `0x41780000`, 256 KB (both size-aligned:
`% 0x40000 == 0`); each maps exactly one logger stream (2 × 256 KB). Attributes:
`AP_PRIVILEGED_READWRITE_USER_READWRITE | TEX_C_B_NORMAL_OUTER_DISABLE_INNER_DISABLE |
BSP_MPU_ATTR_S` (**Shareable normal non-cacheable** — codex r1: this is inter-core shared
memory with CA55; matches regions 8/9's `_S` choice, NOT region 7's). Higher region
numbers override region 10's cacheable attr for exactly the logger window. Both entries
guarded `#if defined(CONFIG_RPMSG_LOGGER)` so the **WL firmware table is byte-identical**
(WL never defines it; drone defines it since Phase E1).
- Consequence: ALL CR8 dcache clean/invalidate calls for the logger SHM become
  unnecessary → DELETED. Barrier spec (explicit, codex r1 — not vague "DMB"): publish
  order = data stores → **`DSB SY`** → `head` store → **`DSB SY`** → KICK send (system
  domain: the observer is CA55 across the DDR interconnect, outside the R8's
  inner-shareable domain — same instruction the existing dcache helpers already end
  with). Consume order on CR8 = volatile `tail`/ACK-state reads, no stale-line risk on NC;
  a `DMB SY` before reusing freed ring space.
  H1 and H2 die structurally (no cache, no stale lines).
- The `mpu_region_table.c` is platform-shared (W3 P1): the change is two `#if`-guarded
  entries in the core0 table (+ core1 left untouched — logger runs on core0/CR8_0 only).
- `tools/check-openamp-memmap.py` MPU layer must learn the new conditional regions
  (expected map: regions 11+12 present iff product defines CONFIG_RPMSG_LOGGER;
  containment: the two windows tile `[0x41740000, 0x417C0000)` == rzv_sdram_layout.h
  literals, each ⊂ old region 10 range), and the gate must DECODE them from the built
  image (init-image-style), not only parse the source. Negative tests: wrong base/size/
  attr/missing `_S`/missing guard/one-of-two-missing → FAIL.
**Fallback (if codex rejects the MPU change):** split `logger_shm_ctrl` into two 32-byte
cache lines — producer line (CR8-owned: magic/buffer_size/head/dropped_bytes/active_fd) +
consumer line (CA55-owned: tail) — `RZV_SDRAM_LOGGER_CTRL_BYTES 32→64`, keep CR8
maintenance per-line. ABI bump, both sides lockstep, less clean; only if (i) is blocked.
**CA55-side evidence (either way):** (a) verify the `/dev/mem O_SYNC` mapping is
non-cacheable on this kernel — read `/proc/<pid>/smaps` attrs + kernel
`phys_mem_access_prot` behavior for this reserved region, plus a behavioral check (write
marker from CR8, immediate visibility on CA55 without any flush); (b) full-ring checksum
stress (G5e): CR8 test writer streams a deterministic LCG byte pattern sized to force ≥4
ring wraps with deliberately unaligned wrap splits; agent drains to a file; host verifies
the byte sequence exactly (catches coherency, wrap math, Device-alignment faults, and
duplicate/lost drain bytes in one test).

### D4 — H3 fix: stale-fd hygiene on BOTH sides + fail-closed capability handshake
**rev2 correction (codex r1 blocker 2): rev1's "agent sanitize is safe against a pre-D4
CR8" was FALSE** — an old CR8 still has `s_logger_fds[]` latched; after the new agent
binds, the old CR8's next stream write simply RE-allocates a sanitized ctrl with the
stale `active_fd = N`, and the new agent drains into fd N of the new process. Sanitize
alone fixes nothing about deployment order.
- **Capability handshake (fail-closed, zero new protocol machinery):** bump the logger
  service name `CFG_RPMSG_SVC_NAME2` `"rpmsg-logger-0"` → **`"rpmsg-logger-1"`**
  (`cr8/openamp/OpenAMP_RPMsg_cfg.h:81` — the SINGLE definition both the CR8 firmware
  and the agent compile from). The name encodes the protocol version (D2 ACK msgs + D4
  reset semantics). Consequences: NEW agent matches only `rpmsg-logger-1` → it can NEVER
  bind a pre-D4 CR8 (which announces `-0`) → fast-path stays off, RPC fallback carries
  logging (today's gated behavior); pre-B agents have the logger compiled out entirely,
  so a NEW CR8 announcing `-1` binds nothing either. Any deployment order is safe BY
  CONSTRUCTION; the bind log line is the runtime proof. Exact-match enforcement (codex
  r2): the agent's NS dispatch already uses `strcmp(name, logger_svc_name) == 0`
  (`custom_agent.cpp:982`) — exact match, no prefix matching; G1 pins the string. Docs
  to update: ADR-0006, glossary/context "rpmsg-logger-0" mentions.
- **CR8:** `cleanup_openamp_transport()` additionally calls a new
  `rzv_logger_stream_reset()`: clears `s_logger_fds[]` AND zeroes each stream ctrl
  (`magic = 0`, `active_fd = -1`) — any fd latched before the disconnect can never route
  to a stream (or be drained) after reconnect.
- **Agent:** in `rpmsg_logger_service_bind`, BEFORE `rpmsg_create_ept` (i.e. before CR8
  can see `stream_ready`), sanitize the mapped region: zero every ctrl header. Defense in
  depth for SAME-version restarts (clears residue from the agent's own previous life);
  the cross-version case is handled by the name bump above, not by sanitize.
- Belt-and-braces: the L4 campaign still deploys CR8 firmware BEFORE the enabled agent.

### D5 — Single ABI header (kills the silent-drift duplication)
New `shared/logger/rpmsg_logger_stream_abi.h` (C/C++, same pattern as
`shared/rpc/openamp_rpc_wire.h`): `log_stream_hdr` (+ msg-type enum incl. FLUSH_ACK),
`logger_shm_ctrl`, `logger_shm_region`, magic, chunk constants, static asserts against
`rzv_sdram_layout.h`. Both `remote_storage_rpc.c` and `custom_agent.cpp` include it;
hand-rolled duplicates deleted. Extend `tools/check-rpc-wire-abi.py` (or a sibling
`check-logger-stream-abi.py`): C+C++ probes assert sizeof/offsetof/magic/msg values.

## 4. Gates

- **G1 — define placement (codex round-2 requirement):** compile-DB proof that the DRONE
  `custom_agent.cpp` command carries `-DCONFIG_RPMSG_LOGGER=1` and a preprocessor probe
  shows `CUSTOM_AGENT_HAS_RPMSG_LOGGER == 1`; WL shows neither. Binary halves: drone agent
  contains the bind/drain code (`strings`: "Logger stream service bind", nm:
  `logger_flush_thread_fn` static — use the .symtab or a marker string), WL agent contains
  NONE of it.
- **G2 — WL no-change:** WL agent `nm -D` defined+undefined identical pre/post **plus
  compile-command/preprocess proof of define ABSENCE** (codex r1: nm alone is not enough
  — assert no `-DCONFIG_RPMSG_LOGGER` in the WL `custom_agent.cpp` command and
  `CUSTOM_AGENT_HAS_RPMSG_LOGGER == 0` by preprocessor probe); WL CR8 firmware md5
  unchanged (MPU entries compiled out, ABI header inclusion is content-neutral for WL —
  WL compiles none of the logger TUs).
- **G3 — drone CR8 firmware:** in-build + objdump evidence: latch logic present,
  flush-ack + fsync-ack waits present (semaphore take with timeout),
  `rzv_logger_stream_reset` called from `cleanup_openamp_transport`, ZERO remaining
  `dcache_*` references in the logger TU (primary D3), regions 11+12 present in the
  built MPU table **decoded from the built image** (init-image-style, per codex r1),
  NS-announce string == `rpmsg-logger-1`; updated memmap gate PASS + its negative tests.
  **Backpressure-shape evidence (codex r2):** source+object proof that the ring-full
  branch of `rzv_logger_stream_write` returns ONLY values ≥ 0 (short count or 0) — no
  negative constant reachable from that branch — so `LogWriterFile`'s fatal
  `written < 0` path (`log_writer_file.cpp:461-501`, UNPATCHED write-failure retry) is
  unreachable from ring-full BY CONSTRUCTION; the only negative return is the
  dead-stream `-EIO` (and it flows through the `remote_storage.cpp:419-422` errno
  conversion). Plus the `syscalls.c _write` px4-branch errno-conversion consistency fix
  present.
  **No-duplicate-write proof (codex r4):** source+object evidence on the patched
  LogWriterFile loop that a SUCCESSFUL write followed by a FAILED fsync (a) marks the
  accepted byte count consumed via `mark_read(written)` exactly once, (b) can NEVER
  re-enter `write_to_file()` with the same `read_ptr`/`available` (the retry-once
  branch is reachable ONLY from `written < 0`), and (c) any fsync retry retries the
  fsync alone, never the write.
- **G4 — ABI:** the new abi-header probe gate PASS (both compilers); grep gate: no local
  redefinition of `log_stream_hdr`/`logger_shm_ctrl` outside the shared header.
- **G5 — board campaign (.141 bench, props off, motors cold; .140 regression):**
  a. **M0-live BASELINE (pre-B agent):** start a real SDLOG session; capture
     `journalctl -u custom_xrce_agent -f | grep --line-buffered '\[RPC\]\[TIME\]'`
     in-session (journald flood lesson); record FS op rates, total_us distribution,
     peak_total_us, `[RPC][WAIT]`, no_buf_retries + the session's `.ulg` dropout stats.
  b. Deploy B (CR8 fw first, then agent — D4 makes either order safe; still: fw → agent).
     Verify bind: "Logger stream endpoint created … SDLOG_PROFILE=17 now safe".
  c. **Logging session over the stream:** `.ulg` parses clean (pyulog), ZERO
     `ulog_message_dropout` regression vs baseline (expect large improvement),
     SHM `dropped_bytes == 0`, journal `[RPC][TIME]` shows FS_WRITE traffic for the .ulg
     fd GONE from the RPC channel.
  d. **Close/tail correctness:** stop logging; verify flush-ack handshake in both logs
     (CR8 RTT/log-mem + agent journal), file tail bytes complete (compare CR8 byte count
     vs file size), no post-close drain writes.
  e. **Checksum/wrap stress** (D3 evidence) ≥4 wraps, unaligned splits, byte-exact.
  f. **Transition latch test:** start logging while agent is DOWN → fd latches RPC; bring
     agent up mid-session → fd STAYS on RPC to close (journal: FS_WRITE continues on RPC);
     next session latches stream.
  g. **Agent restart MID-logging (H3 regression test):** kill/restart agent during an
     active stream session → NEW agent journal shows sanitize, no write to any stale fd
     (no "Logger SHM write failed", no foreign-fd writes — verify via lsof/strace spot
     check), CR8 clears latches, PX4 logger recovers onto a NEW file, old file intact to
     its last drained point, /fmu recovers (existing reconnect gate).
  h. **Concurrent load:** logging + param save + file ops simultaneously; RPC ops healthy,
     no transport-lock starvation regression ([RPC][WAIT] not worse than baseline).
  i. **Reboot + soak:** 1 reboot + 3 agent-restart reconnects; boot RPC ops ≈ baseline
     2412±, /fmu=51, logger rebinds every time.
  j. **WL .140 regression:** agent restart-confirm (WLC1 session + /wl=1) on the re-pinned
     WL build; nothing logger-ish in its journal.
  k. **fsync-ack test (codex r1, hardened r3):** during a stream session, verify
     FSYNC→FSYNC_ACK round-trips in both logs; pull power-loss-style evidence by
     checking on-SD file size advances at fsync points (stat over ssh between fsyncs).
     **Timeout-injection half (codex r3):** set the drain-throttle knob high enough
     that the agent's FSYNC drain+fdatasync exceeds the CR8 500 ms × 2 budget → CR8
     returns -EIO → assert PX4 SEES it (PX4_ERR + `_had_write_error` + close/new-file
     — the patched `fsync()`-returns-int path), not silent success.
     **No-duplicate assert (codex r4):** after the injected fsync failure, verify the
     closed `.ulg` contains NO duplicated byte ranges around the failure point (pyulog
     parse clean + byte-level scan across the last accepted write boundary) — proving
     the write-success-then-fsync-fail path consumed the bytes exactly once and never
     re-entered the write retry.
  l. **Ring-full / backpressure test (codex r1, re-specified r2):** force a sustained
     ring-full condition and assert ALL of:
     - the CR8 ring-full condition actually occurred (RTT/log-mem: bounded-wait
       expiries / `dropped_bytes` diagnostic, short-write returns observed);
     - **the logger session stays ALIVE** — no `_had_write_error`, no backend
       `close_file()/reset()` (PX4 log: the "write failed errno:…" line ABSENT), file
       still open and growing after pressure release;
     - the loss is observable via the PRODUCER mechanism: ULog 'O' dropout records in
       the `.ulg` + the logger status "dropouts:" counter — NOT via session termination;
     - errno/negative-errno convention consistent end-to-end (no raw negative reaches
       `LogWriterFile`);
     - **post-release recovery (codex r3 asserts):** after the throttle is removed, NO
       pending bytes remain stuck (SHM head==tail settles), the file RESUMES GROWING
       (stat over ssh), rates return to baseline, and the session CLOSE drains every
       remaining byte (final file size == produced bytes − producer-accounted dropouts;
       pyulog clean).
     **Fault injection (codex r2): deterministic drain-throttle knob is the primary
     method** — agent env var `RZV2H_LOG_DRAIN_THROTTLE_US` (read once at startup,
     **value logged + clamped to a sane max — codex r3 condition for shipping it in the
     production binary, default 0 = off**) inserts a usleep into
     `process_shm_stream_sync` per chunk, throttling ONLY the logger drain
     (RPC/DDS/OpenAMP untouched). `SIGSTOP` of the whole agent stays as a secondary
     chaos test (it also exercises KICK/FLUSH timeout behavior) but is not the
     acceptance vehicle.
  m. **Cross-version fail-closed test (codex r1, D4):** deploy the ENABLED agent against
     the OLD (pre-B) CR8 firmware deliberately → agent must NOT bind (`rpmsg-logger-0`
     ≠ `rpmsg-logger-1`), logging keeps working on RPC fallback; then deploy the new
     firmware and confirm bind.
- **M0-live AFTER (same protocol as a):** before/after attribution table goes in the
  evidence record.

## 5. PR decomposition (each gated; platform + drone lockstep where noted)

1. **PR-L1 (platform+drone, inert):** D5 shared ABI header + both sides consume + ABI
   gate. Parity: drone CR8 objects byte-identical (header content == current duplicates),
   agent unaffected (logger still compiled out). WL untouched.
2. **PR-L2 (drone CR8 + platform MPU/cfg/gate + PX4-FORK LogWriterFile patch — codex
   r5 scope correction: the fork patch is first-class L2 content, not implied):**
   D2 latch + acked flush/fsync + backpressure (CR8 half) + D4 CR8 reset + name bump
   `rpmsg-logger-1` + D3 MPU regions 11+12 + dcache-op removal + memmap-gate update
   **+ the px4 fork patch (D2.4: `fsync()`→int, call-local out-param, split
   write-failure vs post-write-fsync-failure caller logic — lands on
   `feature/ros2-follow`, drone re-pins px4 in the same lockstep)**. Behavior-inert claim
   (to be attacked + board-proven, not assumed): with the agent logger OFF nothing binds
   the (renamed) service → `logger_stream_ready()` never true → latch always lands RPC,
   flush/fsync/backpressure never invoked; the only externally visible deltas are the NS
   announce name and the MPU attr of a window nothing else touches. Board: .141
   reboot-confirm (fw md5 changes) — RPC ops baseline, /fmu, logging still works on RPC
   fallback (a full RPC-path logging session).
3. **PR-L3 (platform agent, still OFF by default):** D2 agent ACK/fdatasync + D4
   sanitize + D1 plumbing (variable + CMake apply; presets NOT yet setting it). G1
   negative half + G2. Cross-version safety comes from D4's name bump (L2), not from
   deployment order.
4. **PR-L4 (ENABLE, one line in preset-drone.cmake):** G1 positive half + full G5 board
   campaign (incl. k/l/m) + M0-live before/after. Merge only on full campaign PASS.

## 6. Codex round-1 resolutions (was: open questions; verdict REQUEST-CHANGES, all
incorporated above)

1. Latch+ACK both: **approved**. 500 ms × 2 bounded wait accepted; final timeout **must
   return visible failure after the cleanup FS_CLOSE** → D2.2 returns -EIO.
2. MPU primary acceptable **only as two aligned 256 KB regions** (rev1's single 512 KB
   region was invalid — alignment fact error); `BSP_MPU_ATTR_S` required → D3 rewritten;
   ctrl line-split remains the fallback.
3. Agent zero-all sanitize fine **only after version/order safety** — it is NOT a safe
   agent-first migration → D4 adds the `rpmsg-logger-1` name-bump handshake; sanitize
   demoted to same-version defense-in-depth.
4. `shared/logger/` home: **approved**; sizeof/offsetof/msg-value probes required (G4).
5. Restart mid-log bar: "old file intact to last acked/drained point + VISIBLE error +
   new file" is the accepted criterion; exact tail recovery is out of scope (no
   journal/replay protocol).
6. fsync no-op: **rejected** → D2.4 FSYNC/FSYNC_ACK drain+fdatasync, -EIO on timeout.

## 7. Codex round-2 resolutions (verdict REQUEST-CHANGES on D2.5 only; incorporated)

1. **D2.5 -EAGAIN claim REJECTED — codex was right and the fork code confirms it**
   (`LogWriterFile` fatal path on `written < 0`; dropout accounting is producer-side).
   → rev3 short-positive-write backpressure (codex option 1, no PX4 patch); errno
   boundary verified at `remote_storage.cpp:419-422` + `syscalls.c _write` consistency
   fix gated in G3. 20 ms/1 ms accepted as STARTING parameters only.
2. D2.1–D2.4: **APPROVED** (latch, FLUSH_ACK + -EIO close, CR8-owned release, fsync ACK).
3. D3: **APPROVED** with minor follow-up (two 256 KB regions + SY barriers conservative
   but defensible; benchmark later if needed).
4. D4: **APPROVED**; exact NS-name match must be enforced → verified `strcmp` exact at
   `custom_agent.cpp:982`, pinned in G1.
5. D1: **APPROVED**. D5: **APPROVED** subject to D2.5 (now resolved — visible failure as
   controlled backpressure/dropout, not log termination).
6. G5l: SIGSTOP demoted to chaos test; deterministic drain-throttle knob added as the
   acceptance vehicle.

## 8. Codex round-3 resolutions (verdict: REQUEST-CHANGES on the full design — 2 false
claims, both confirmed on code — + EXPLICIT APPROVE for PR-L1 to start)

1. **P1-a (was §8.1):** "return 0 → writer immediately re-attempts" was FALSE — after
   `mark_read(0)` the loop reaches `pthread_cond_wait` and retries only on the next
   producer `notify()` (`log_writer_file.cpp:471/:533-541`, `logger.cpp:926`); the
   stop/close path drains without waiting. → D2.5 wording corrected; G5l gained the
   post-release-recovery asserts (no stuck bytes, file resumes, close drains all).
2. **P1-b:** "fsync caller sees the failure" was FALSE — `LogFileBuffer::fsync()` is
   `void`, discards `::fsync` result (`:742-749`); `write_to_file` returns only the
   write result (`:788-793`) despite the board layer's correct `-1`+`errno`
   (`remote_storage.cpp:483`). → D2.4 adds the px4-fork patch (fsync→int + both call
   sites treat failure as visible durability error); G5k injects an FSYNC_ACK timeout
   and asserts PX4 sees it.
3. D2.5 direction PASSES; throttle knob accepted in the production binary IF default
   off + value logged + clamped (incorporated).
4. **PR-L1 (ABI header, inert) is APPROVED to start now**; L2/L4 remain blocked until
   this rev4 is confirmed.

## 9. Codex round-4 resolutions (verdict REQUEST-CHANGES; incorporated)

1. P1-a CLOSED (loop-shape wording correct). Ref corrections applied: producer notify
   = `logger.cpp:926`; `notify()` = `pthread_cond_broadcast`
   (`log_writer_file.h:101-104`); `logger.cpp:1295` is write_message/dropout
   accounting, not the notify.
2. P1-b NEW BLOCKER (correct, and worse than the original): the rev4 "same path as
   write failure" shape would let the retry-once branch (`:459-466`) REWRITE bytes the
   first `::write` already accepted → duplicated data in the `.ulg`. → D2.4 rewritten:
   write-failure keeps retry-once; write-success-then-fsync-failure consumes the bytes
   (`mark_read`) first, never re-enters `write_to_file`, optionally retries the fsync
   itself once, then terminal `_had_write_error` + close/new-file. G3 + G5k gained the
   no-duplicate-write proofs.
3. Codex confirmed: fatal visible durability error is RIGHT (warn-only too soft);
   "same as write failure" may match only the TERMINAL outcome, never the retry
   behavior. PR-L1 unaffected (already executed under round-3 approval).

## 10. Codex round-5: **APPROVE full design** (2026-06-10) — L2 design may begin

P1-b closed (split verified against the real hazard: retry only on `written < 0` at
`:459-466`, `mark_read` at `:471-473`; fsync outcome must not fold into the write
return). Two non-blocking implementation notes, INCORPORATED as requirements:
1. **Fsync-outcome plumbing: prefer a call-local out-param or small return struct over
   a persistent member flag.** If a member flag is ever used anyway, G3 must
   additionally prove it is RESET on every `write_to_file()` call and cannot leak a
   stale fsync failure into the next write. (D2.4 wording updated accordingly.)
2. **PR-L2 scope explicitly includes the PX4-fork LogWriterFile patch** (§5 updated —
   it was described as mostly CR8/platform work).
G3/G5k proofs accepted as closing P1-b provided they confirm the fsync retry never
re-calls `write_to_file()` with the same buffer.
