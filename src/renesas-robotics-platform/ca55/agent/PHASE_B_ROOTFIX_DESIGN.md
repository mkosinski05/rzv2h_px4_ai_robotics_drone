# Phase B — Root-fix design (removes the 3 DDS workarounds)

Status: **v3** (B3 + B1 closed, B2 epoch ordering fixed). Phase B
replaces the temporary workarounds from the WL DDS bringup with proper fixes so the
platform core agent + CR8 client bring up DDS with **no workaround**. Phase C (WL
consumes the platform agent) is gated on all three passing on hardware.

**Gates are SEPARABLE deliverables, NOT operationally independent:** B1 timing
changes can expose B2 races; B3 false reconnects can mask B2/B1 results. Therefore a
fixed order is required.

**Execution order: B3 → B2 → B1.** B3 is CA55-side, low blast-radius, and
removes a false-reconnect source that would otherwise mask the others. B2 next
(directly governs restart behavior). B1 last (MHU changes have the largest blast
radius and can destabilize debugging of B2).

**Rollback discipline (all gates):** each workaround stays **feature-flagged** until
its root-fix passes HW with the workaround disabled. Per gate: (1) implement root-fix,
(2) validate with workaround **disabled**, (3) remove/default-off the workaround in a
**separate** commit. Rollback = flip a flag / revert one commit — never "rebuild the
old agent tree".

Convention: propose fix → build → load (J-Link CR8 / deploy agent) → capture
`running.log` + `running_ca55.log` → verify. All gates need HW iteration.

---

## B3 — Idle-session liveness policy (retire CR8 keepalive ping)  — **DO FIRST**

**Current workaround:** CR8 `dds_client_task_fn` sends a 1-byte ping every 10 s
because the CA55 agent's "no data from CR8 for 30 s → reconnect" watchdog counts CR8
*application* data; a subscriber-only CR8 with no commands sends none → false-dead.

**Why the naive fix is wrong:** "reset watchdog on any XRCE traffic" fails —
a subscriber-only session with no commands is **legitimately silent** (reliable
heartbeats follow outstanding reliable data; an idle session has none). Removing the
keepalive while still requiring traffic every 30 s recreates the bug. Also, keying
liveness on *raw transport bytes* gives false-alive for garbage/zombie frames.

**Fix — LOCKED to policy (a):** for this robot the CR8 control-side
watchdog owns motor safety, so CA55 reconnect churn during legitimate idle is worse
than no idle reconnect. **Once an XRCE session is established, do NOT kill it for idle
silence.** Reconnect ONLY on a concrete failure signal:
- OpenAMP endpoint unbind,
- virtio status-clear (peer reset),
- `rpmsg_send` failure,
- XRCE session create failure / explicit transport error.

The app-data "no data 30 s" watchdog is removed for established sessions. (An
agent-initiated active probe is a possible *later* availability feature, not Phase B.
Option "keep the ping" is rejected — it does not remove the workaround.)

**Hook location:** the reconnect triggers above already live in the reconnect SM /
OpenAMP callbacks (CR8 `uxrce_unbind_cb`, `hil_check_peer_alive`; CA55 unbind/status).
Do NOT key liveness on raw RPMsg bytes (false-alive for zombie/garbage frames).

**Flag:** CR8 keepalive stays until B3 validated; then removed in a separate commit.
**Validate:** keepalive removed, subscribe-only, **idle > 5 min, 0 reconnect**.
Negative test: **kill + restart the CA55 agent** → CR8 observes unbind/status-clear or
`rpmsg_send` failure → the **restarted** agent establishes a clean session with no CR8
keepalive. (The killed process can't reconnect itself — the restarted one does.)

**Files:** CA55 `ca55/agent/core/custom_agent.cpp` (watchdog / `cr8_activity_touch`);
CR8 `cr8_dds_session.cpp` (remove/demote keepalive). **Risk: LOW.**

---

## B2 — Virtqueue reset handshake with barrier (retire `avail->idx` bump)

**Current workaround:** `platform_apply_avail_idx_workaround()` bumps shared vring
`avail->idx` by 1 on force-bind because, on a CA55-only restart, CR8's private
`vq_available_idx` can be stale (== `avail->idx`) → CR8 sees no buffer → can't send
its NS announce.

**Why "just zero + add buffers" is insufficient:** CA55 clearing status then
immediately zeroing/adding buffers does NOT guarantee CR8 has observed status=0 and
reset its private `vq_available_idx`. If CA55 re-adds buffers while CR8 still holds
old vq state, the same race persists, just harder to see.

**Fix — FULL epoch/generation barrier is MANDATORY.** A bare
"wait-with-timeout" is rejected: a stale ack bit in shared memory is exactly the
warm-restart class of bug this phase must eliminate. Strictly two-staged:
1. Shared control region gains `reset_epoch` (CA55-owned) + `cr8_reset_ack_epoch` +
   CR8 `ready` flag at defined offsets.
2. **Stage 1 — reset barrier (ORDER IS CRITICAL):** CA55 must publish the new epoch
   BEFORE signalling reset, otherwise CR8 can observe `status=0` while the new epoch
   is still invisible, reset, and ack the *old* epoch → CA55 then waits for the new
   epoch and times out. Correct order:
   - CA55: **write/increment `reset_epoch` → barrier/cache-flush → THEN clear virtio
     status (signal reset) → WAIT** (timeout→fail/log) until
     `cr8_reset_ack_epoch == reset_epoch`.
   - CR8: after observing status-clear (`hil_check_peer_alive` detects status→0),
     **read `reset_epoch`**, tear down the vdev, reset the virtqueue
     (`vq_available_idx=0`; fresh `virtqueue_allocate` memsets), set `ready=0`, then
     **write `cr8_reset_ack_epoch = reset_epoch`** (matching the value it just read).
3. **Stage 2 — host buffers then go:** only AFTER observing the matching ack does
   CA55 zero the vrings, add N buffers, and set `DRIVER_OK`.
4. **CR8 advertises ONLY after observing the new `DRIVER_OK`/ready state** — it must
   NOT ack-then-immediately-re-advertise before the host buffers are valid.
5. Net: ordered (reset → ack → host-ready → advertise); both sides start from a
   known (0, N) state every connect → no bump.

**Memory ordering / cache (required):** the `reset_epoch`/`ack`/`ready` fields and the
vring zero/add/`DRIVER_OK` sequence MUST use the same MMIO/shared-memory access
discipline as the existing OpenAMP code — explicit barriers + cache maintenance if the
control region is cacheable. A logically-correct epoch protocol still fails on
visibility ordering without this.

**Flag:** `XRCE_DISABLE_AVAIL_IDX_FIX` already exists (force-bind fallback). After B2,
default the fallback OFF, then delete in a separate commit.

**Validate (4 reboot cases are necessary but NOT sufficient):**
- Base 4: cold / CA55-only / CR8-only / both restart — establish with workaround
  disabled.
- **Adversarial loops:** 20–50 CA55-agent restarts while CR8 runs; restart **during
  entity creation**; restart while 50 Hz commands active; **delayed** CR8 reconnect
  after CA55 already DRIVER_OK. All with the workaround disabled.

**Files:** CA55 `ca55/agent/core/platform_info.c` (epoch barrier + zero avail-idx);
CR8 `HilBridge`/`src/runtime`/`src/platform/rsc_table` (status-clear → vq reset + ack
epoch). **Risk: MEDIUM.**

---

## B1 — MHU/IPI notify-path alignment (retire `platform_poll` RX fallback)  — **DO LAST**

**Current workaround:** CR8 `cr8_dds_transport_read()` polls the vring every ~2 ms
because the CA55→CR8 kick lands on a channel the CR8 OpenAMP IPI ISR doesn't listen
on; the ISR never gives `s_rx_sem`.

**Correct the premise:** the kick channel is NOT necessarily
`comm_core_uxrce` (CLI `-u`). With the **shared vdev0**, the UXRCE endpoint lives on
`rpdev_rpc`; the kick follows the **rdev's** rproc/notify path (created by the RPC
thread, likely `comm_core_rpc`). Changing `-u` while the vdev is RPC-created fixes
nothing.

**Fix — trace the ACTUAL notify path first, then align ≥5 places:**
Trace: `rpmsg_send(rp_ept_uxrce)` → `rp_ept_uxrce.rdev` → `rpmsg_virtio_device` →
`remoteproc priv` → `mbx_chn_id / notify_id / irq_info`. Document the *actual* rdev
notify path (not the CLI flag). Then make these agree:
1. CA55 actual rdev notify path (the channel the kick really uses).
2. CA55 `chn_info` / `send_type_info` (MHU send-type table).
3. CR8 OpenAMP `notify_id` / vring `notifyid` / resource table.
4. CR8 interrupt controller / FSP / NVIC-GIC IRQ routing.
5. Linux DT / UIO `mhu` node.
6. **The actual doorbell payload / `notify_id` written into MHU-SHM, and the CR8-side
   clear/dispatch path** — aligning channel numbers is not enough if CA55 writes one
   `notify_id` and the CR8 ISR clears/dispatches a different one.
Diff WL vs drone is *useful but not sufficient* — the shared-vdev WL topology differs
from drone.

**Flag:** `CR8_OPENAMP_RX_POLL_FALLBACK` (compile flag). Validation MUST build with it
**=0** (poll disabled) — and the poll must not run *before* `xSemaphoreTake` (else it
steals work and the ratio lies). Prove DDS works on the ISR path alone. After B1
passes, `platform_poll` is **compiled out of the production read path** (lab
diagnostic only, default off) — it must NOT remain in the production path as a
"diagnostic", or it will keep masking IRQ regressions.

**Validate:** with poll disabled, 50 Hz traffic works; `g_openamp_poll_fallback_count`
stays 0 with poll re-enabled. Negative test: deliberately wrong MHU channel →
fallback/drops increase or it fails as expected.

**Files:** CR8 `src/runtime/*` (IPI/openamp), `src/platform/rsc_table.*`, DTB `mhu`;
CA55 `ca55/agent/core/platform_info.c`. **Risk: HIGH** — MHU is shared by all
OpenAMP channels; validate RPMsg loopback before DDS.

---

## Negative / adversarial tests (cross-gate)
- Wrong MHU channel ⇒ poll-fallback/drops increase or expected failure (B1).
- `XRCE_DISABLE_AVAIL_IDX_FIX=1` ⇒ clean path still establishes (B2).
- No commands for 5 min ⇒ 0 reconnect (B3).

## B2 implementation plan (grounded survey, 2026-05-29)

Status: B3 done+pushed (WL 5c40bf0 + e10b910). B2 NOT started — to be implemented in
a fresh session, starting with a review of THIS implementation plan.

Survey findings (foundation):
- Shared resource table `struct remote_resource_table` (mirrored in CR8
  `src/platform/rsc_table.h` and the agent's `uXRCE_DDS_Agent/src/platform_info.*`
  rsc layout) contains `my_fw_rsc_vdev` with `uint8_t status` + `reserved[]` — the
  home for the new epoch fields (MUST be byte-identical layout on both cores).
- CR8 `HilBridge.cpp::hil_check_peer_alive()` already reads `rt->rpmsg_vdev.status`
  and detects status→0 (CA55 reset).
- CA55 `platform_info.c::virtio_clear_status()` sets `rt->rpmsg_vdev.status=0`
  (called at teardown, ~lines 443/590); "clear stale vring before DRIVER_OK" exists.
- `platform_apply_avail_idx_workaround()` (the bump to retire) lives in the WL agent
  copy `uXRCE_DDS_Agent/src/platform_info.c`; platform core does NOT have it.

Steps:
- **Step 0** — add `uint32_t reset_epoch` (CA55-written) + `uint32_t cr8_reset_ack_epoch`
  (CR8-written) to the shared resource table at an AGREED offset (extend `reserved[]`);
  identical in both rsc_table copies. Add a `ready` flag if needed.
- **Step 1 (CA55, agent platform_info.c)** — teardown order EXACTLY:
  `write/inc reset_epoch → barrier + cache-flush → virtio_clear_status (signal reset)
  → WAIT cr8_reset_ack_epoch==reset_epoch (timeout→fail/log) → zero vrings + add N
  buffers → set DRIVER_OK`.
- **Step 2 (CR8, HilBridge.cpp + platform_info.c)** — on status→0: `read reset_epoch
  → teardown vdev + reset virtqueue (vq_available_idx=0) → ready=0 → write
  cr8_reset_ack_epoch=that epoch`; re-advertise ONLY after observing DRIVER_OK.
- **Step 3** — delete `platform_apply_avail_idx_workaround()` + the
  `XRCE_DISABLE_AVAIL_IDX_FIX` gate (separate commit, after HW validation).

Memory ordering: epoch/ack/status + vring zero/add/DRIVER_OK use the SAME MMIO/cache
discipline as existing OpenAMP (barriers; cache maintenance if region cacheable).

Per-gate workflow: implement Step 0+1 → build → code review → Step 2 → review
→ HW validate (4 reboot + adversarial 20-50 restart, with avail-idx workaround
disabled) → Step 3.

## Exit criteria → Phase C
B3, B2, B1 each validated on HW **with their workaround disabled**, plus the WL HW
gates (`docs/dds_hw_validation_checklist.md`) and the drone regression smoke test.
Only then does WL switch to consume `ca55/agent` (Phase C1, pinned `.repos` SHA +
`contracts/wl_xrce_contract.json` CI drift-check).
