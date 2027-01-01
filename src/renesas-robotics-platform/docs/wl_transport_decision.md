# ADR — WL CR8 Transport Direction (Option A vs B)

> Status: **Proposed** — pending team decision.
> Authors: platform team.
> Last updated: 2026-05-24.
>
> This ADR must be read alongside
> [cr8_runtime_options.md](cr8_runtime_options.md) (trade-off table) and
> [hil_real_hardware_flow.md](hil_real_hardware_flow.md) (HIL/real-hardware
> flows). It does not change any code or ABI this round.

---

## 1. Inventory — current WL CA55↔CR8 message path

### 1.1 Message type and wire format

```
AiCommandPacket (18 bytes, packed):
  uint32_t header;        // 0x48494C42  "HILB"
  uint8_t  type;          // 3 = TYPE_AI_COMMAND
  float    linear_x;      // target speed  (m/s)
  float    angular_z;     // target yaw rate (rad/s)
  uint8_t  jump_trigger;  // 1 = request jump
  uint32_t timestamp_ms;  // monotonic clock (CA55)
```

Defined twice (no shared header):
- CR8: `src/app/drivers/hil/HilBridge.h:45`
- CA55: `uXRCE_DDS_Agent/src/custom_agent.cpp:170`

### 1.2 CA55 source (send side)

File: `uXRCE_DDS_Agent/src/custom_agent.cpp`

```
AI thread (DRP-AI, ~30 fps inference)
    │ ai_update_obstacle_packet()
    ▼
ObstacleAvoidPacket (shared, mutex-protected)
    │ ai_forward_thread_func() @ ~100 Hz, pinned CPU0
    ▼
AiCommandPacket (mapped from ObstacleAvoidPacket)
    │ rpmsg_send_retry(&rp_ept_hil, ...)
    ▼
RPMsg endpoint "rpmsg-hil" (custom service name, not ch0/ch1/ch2)
```

The WL agent also has an `rp_ept_uxrce` XRCE-DDS endpoint (same code base as
the drone agent). `uxrce_svc_name` starts as `NULL` globally but is assigned
`CFG_RPMSG_SVC_NAME1` (`"rpmsg-service-1"`) during agent init at line 1618 of
`custom_agent.cpp`. The endpoint code and service name assignment are therefore
**present**; the unresolved questions are:
- whether `comm_core_uxrce = 5` (line 368, the default) maps to the intended
  RPMsg vdev/channel for a WL build (see §6 pre-conditions);
- whether the WL CR8 firmware advertises `"rpmsg-service-1"` so the CA55 agent
  can complete the endpoint bind;
- whether a WL command subscription path exists on CR8 (it does not today).

### 1.3 CR8 receive side

File: `src/app/drivers/hil/HilBridge.cpp`

- RPMsg endpoint `"rpmsg-hil"` created via `rpmsg_create_ept()`.
- `hil_endpoint_cb` fires on every incoming RPMsg message.
- Identifies `AiCommandPacket` by size check (`== sizeof(AiCommandPacket)`)
  + header/type validation.
- Delivers to `g_aiCommandQueue` via `xQueueOverwriteFromISR()` — depth 1,
  overwrite semantics (latest command always wins, no backlog).

```
rpmsg_endpoint_cb ("rpmsg-hil")   ← ISR / transport thread context
    │ xQueueOverwriteFromISR()
    ▼
g_aiCommandQueue (depth=1, FreeRTOS QueueHandle_t)
    │ xQueueReceive(&aiCmd, 0)      ← non-blocking, called each control tick
    ▼
ControlTask::readAiInput()
```

### 1.4 Control loop consumption

File: `src/app/tasks/ControlTask.cpp`

| Parameter | Value |
|---|---|
| Control loop rate | **1 kHz** (`CONTROL_PERIOD_MS = 1`, `vTaskDelayUntil`) |
| AI command receive rate | ~100 Hz (CA55 `ai_forward_thread_func`) |
| Queue poll | `xQueueReceive(_aiQueue, &aiCmd, 0)` — non-blocking |
| Failsafe timeout | **500 ms** — `AI_TIMEOUT_MS` → zero `_targetSpeed`, `_targetYawRate` |
| RC override logic | If RC CH3 > 1050 (throttle active): AI only overrides `_targetYawRate`; AI does not set `_aiActive` |
| Queue depth | 1 (overwrite); exactly one pending command at any time |

### 1.5 What `/cmd_vel` does today

`wl_follower_node` on CA55 subscribes `/active_track/target` and publishes
`/cmd_vel` (Twist) on the ROS 2 graph. This topic **does not currently reach
CR8**. It is consumed only by CA55-local nodes (SIL, simulation, Gazebo
bridge). The path from `/cmd_vel` to CR8 is unimplemented in the current
production WL firmware.

### 1.6 Motor control loop

`ControlTask::sendCommands()` drives 6 motors:
- Joints 0–3: `MitCommandData` via CAN (CyberGear / Gim6010 MIT-mode).
- Wheels 4–5: `MitCommandData` via CAN.
- Motor commands are clamped to `_config.maxMotorTorque` before sending.
- The **motor watchdog** fires in `readAiInput()` if no AI command arrives
  within `AI_TIMEOUT_MS` — zeroes `_targetSpeed` and `_targetYawRate` before
  `computeControl()` runs. The watchdog does not block the control loop.

---

## 2. Gap analysis — what "production transport" requires

From the inventory, the current path is:

```
CA55 DRP-AI inference → RPMsg "rpmsg-hil" → CR8 FreeRTOS queue → ControlTask
```

For a production system where **CA55 ROS 2 algorithm output** (not raw DRP-AI
inference) drives the WL robot:

| Required capability | Current state | Gap |
|---|---|---|
| CA55 ROS 2 `/cmd_vel` reaching CR8 | Not implemented | Gap |
| `/active_track/target` → CR8 via a defined transport | Not implemented | Gap |
| Structured message contract (topic name + schema) at CA55↔CR8 boundary | Absent — `AiCommandPacket` is an opaque binary header, no DDS type | Gap |
| `/cmd_vel` timeout reflected on CR8 (not just DRP-AI timeout) | Failsafe exists for AI commands; no /cmd_vel failsafe | Gap |
| Feedback from CR8 (odometry, motor state) to CA55 ROS 2 | Not implemented | Gap |

A production transport needs to address all five. Option A and Option B
represent two different ways to close these gaps.

---

## 3. Option A — FreeRTOS queues + uXRCE-DDS client

### What changes

- Add a uXRCE-DDS client library to WL CR8 firmware (the same client family
  PX4 uses, not PX4-specific — there is a standalone Micro-XRCE-DDS-Client
  library).
- Add a uXRCE-DDS client path on CR8, bound to ch1 (`rpmsg-service-1`, the
  existing XRCE-DDS slot in a WL build, using `CFG_RPMSG_SVC_NAME1`).
  **Do not remove `"rpmsg-hil"` immediately.** Keep it conditionally compiled
  (`#ifdef WL_HIL_BUILD` or similar) until the Option A path achieves parity
  with the current `AiCommandPacket` delivery and all HIL regression tests
  pass. Retire `"rpmsg-hil"` in production builds only after parity is
  proven.
- The uXRCE-DDS client subscribes `/wl/in/cmd_body` (`rzv2h_chassis_msgs/msg/CmdBody`)
  on the CA55 ROS 2 graph. `geometry_msgs/Twist` is insufficient — it has no
  `jump_trigger` field. Internally it delivers deserialized data via the
  existing FreeRTOS queue pattern already in ControlTask.
- The existing queue / failsafe / RC override logic in `readAiInput()` is
  mostly unchanged. Only the queue producer changes (from `hil_endpoint_cb`
  to a uXRCE-DDS subscription callback).
- CA55 side: `wl_follower_node` publishes `/wl/in/cmd_body`, CA55 agent
  routes it through the existing `rp_ept_uxrce` endpoint (which is already
  wired in the WL agent, just not currently used for WL commands).

### Preserved invariants

- OpenAMP/RPMsg remains transport — the uXRCE-DDS client rides on ch1 exactly
  as PX4 does.
- Motor watchdog stays on CR8, unchanged.
- Control loop is `vTaskDelayUntil` at 1 kHz, unchanged.
- No new RPMsg channel or ABI change — `comm_core_uxrce` is fixed to an even
  value (0 or 2) in the WL agent env, keeping ch1 aligned.
- The `"rpmsg-hil"` endpoint for HIL mode can coexist or be conditionally
  compiled (HIL build vs production build).

### What is easy to reuse

- `g_aiCommandQueue` + `xQueueOverwriteFromISR` pattern → keep as-is.
- `ControlTask::readAiInput()` → only change the queue struct type.
- WL `custom_agent.cpp` already has `rp_ept_uxrce` wiring and assigns
  `uxrce_svc_name = CFG_RPMSG_SVC_NAME1` during init. The remaining work is
  validating `comm_core_uxrce` for the WL deployment and adding CR8-side
  subscription logic.

---

## 4. Option B — micro-ROS rclc node on CR8

### What changes

- Add rcl / rclc / rmw_microxrcedds_c to WL CR8 firmware.
- `ControlTask::run()` loop is refactored: either the rclc executor spins
  inside the control loop, or a separate FreeRTOS task hosts the executor
  and hands off commands via a queue.
- If the executor is inline in the control loop, `rclc_executor_spin_some()`
  replaces `xQueueReceive()` in `readAiInput()`.

### Issues for WL specifically

- **Real-time regression risk**: the rclc executor processes all pending
  callbacks inside a single `spin_some()` call. If multiple messages
  arrive during one 1ms control tick, the executor may run longer than the
  tick budget. The control loop currently uses `vTaskDelayUntil` for
  deterministic timing; rclc executor has variable latency.
- **Refactor surface**: `ControlTask::run()` must be restructured to
  accommodate rclc lifecycle (init, executor, timer callbacks). This is not
  a localized change.
- **Separate executor task**: if rclc runs in its own task, we re-introduce
  the same inter-task queue we already have — minus the ergonomics benefit
  that motivated Option B.
- The rcl/rclc dependency chain adds ~200–400 kB of firmware to a CR8 that
  currently has tight memory constraints (CR8 SDRAM is 8 MB shared with
  OpenAMP IPC region).

---

## 5. Recommendation: Option A

Recommend **Option A (FreeRTOS queues + uXRCE-DDS client)** as the first
production transport for WL CR8.

Reasons:

1. **Minimal control loop disruption.** `ControlTask::run()` keeps its
   `vTaskDelayUntil` 1kHz structure. Only the queue producer changes.
2. **WL agent already has the uXRCE endpoint wired.** `rp_ept_uxrce` and
   its bind/unbind callbacks exist in `uXRCE_DDS_Agent/src/custom_agent.cpp`.
   `uxrce_svc_name` already resolves to `CFG_RPMSG_SVC_NAME1`
   (`"rpmsg-service-1"`) during init; no new service name is needed. The
   remaining gaps are: validating `comm_core_uxrce` maps to the correct
   vdev/channel for a WL build, verifying CR8 advertises `"rpmsg-service-1"`,
   and adding the WL command subscription path on CR8.
3. **Queue/failsafe logic is correct and tested.** `AI_TIMEOUT_MS = 500ms`,
   RC override, `xQueueOverwriteFromISR` semantics — all preserved.
4. **Smaller dependency footprint.** Only Micro-XRCE-DDS-Client library (no
   rcl/rclc/rmw chain). The PX4 team has already debugged this library on
   the same SoC.
5. **Aligns with platform transport model.** Option A keeps the same
   transport pattern as PX4 (uXRCE-DDS client ↔ OpenAMP ch1 ↔ CA55 agent).
   A single mental model covers both robots.
6. **HIL compatibility.** The `"rpmsg-hil"` endpoint can be conditionally
   compiled alongside uXRCE for HIL builds, or it can be replaced entirely
   (simulated sensor data is injected at the same queue interface).

Option B is not recommended for the **first** production transport because it
requires restructuring the control loop and adds a larger dependency chain
without a proportional benefit given the 1kHz hard-deadline constraint. It
can be reconsidered if app-level ergonomics become a bottleneck after Option A
is shipped.

---

## 6. Pre-conditions before Option A implementation

> These are open items that must be resolved in code before any transport
> migration. They are listed here for tracking; implementation is out of
> scope for this ADR round.

| Item | Detail | File |
|---|---|---|
| Validate `comm_core_uxrce` for WL | Default is `5` (`uXRCE_DDS_Agent/src/custom_agent.cpp:368`). This is an index into the `ids[]` array. Verify which vdev/channel index `5` maps to in the WL RPMsg config; it must be an **even** value targeting vdev0 ch1. If not, change the WL deployment default (via env var `-u` or config). Validate against `rpmsg_abi.md`. | `uXRCE_DDS_Agent/src/custom_agent.cpp:368` |
| Verify service name for WL | `uxrce_svc_name` is assigned `CFG_RPMSG_SVC_NAME1` (`"rpmsg-service-1"`) at init (line 1618). **Do not change this to a WL-specific name** — use the existing `"rpmsg-service-1"` for Option A. A service name change would be an ABI/config change requiring both CA55 and CR8 to be updated simultaneously. | `uXRCE_DDS_Agent/src/custom_agent.cpp:1618` |
| Verify CR8 advertises `rpmsg-service-1` | In the current WL CR8 firmware, the XRCE-DDS endpoint (`rpmsg-service-1`) is not advertised by CR8 — only `"rpmsg-hil"` is. For Option A, CR8 must create and advertise the `rpmsg-service-1` endpoint alongside (or replacing in production builds) `"rpmsg-hil"`. | `src/app/drivers/hil/HilBridge.cpp` |
| Define WL topic schema | `/wl/in/cmd_body` message type. `geometry_msgs/Twist` does not carry `jump_trigger` or `posture_mode`; a custom `rzv2h_chassis_msgs/CmdBody` does. **Resolved in Phase 3.5** — see [wl_chassis_interfaces.md](wl_chassis_interfaces.md). | [interfaces.md](interfaces.md) + [wl_chassis_interfaces.md](wl_chassis_interfaces.md) |
| Unify `AiCommandPacket` struct | Currently duplicated in HilBridge.h and custom_agent.cpp. In Option A production mode, replace entirely with a DDS-typed message; the binary header format is retired. Keep the struct during the HIL coexistence period. | `src/app/drivers/hil/HilBridge.h:45`, `uXRCE_DDS_Agent/src/custom_agent.cpp:170` |
| Clarify `jump_trigger` in new schema | `AiCommandPacket.jump_trigger` is a 1-byte field. In a typed DDS message this must be an explicit named field (bool or uint8) in the IDL. Semantics (edge-triggered vs level) must be documented. | `docs/interfaces.md` |

---

## 7. Safety constraints (unchanged in either option)

The following invariants from [safety.md](safety.md) and
[hil_real_hardware_flow.md](hil_real_hardware_flow.md) apply regardless of
transport choice:

- **Motor watchdog stays on CR8.** In `ControlTask::readAiInput()`, the
  `AI_TIMEOUT_MS = 500ms` check zeros velocity if no command arrives. This
  timeout must remain in CR8 FreeRTOS code; it must not be delegated to CA55.
- **OpenAMP/RPMsg is transport only.** Changing from `"rpmsg-hil"` to
  `rpmsg-service-1` / uXRCE-DDS does not change this invariant.
- **No new RPMsg channel.** Option A uses the existing ch1 slot in a WL
  build; Option B uses the same slot.
- **Control loop timing unchanged.** Both options must preserve
  `vTaskDelayUntil`-based 1kHz scheduling. No transport adapter may block
  the control thread.
- **HIL sim must match real-provider contract.** Once Option A reaches parity
  and `"rpmsg-hil"` is retired in production builds, the HIL simulator must
  publish `/wl/in/cmd_body` (uXRCE-DDS typed message) with the same schema
  as the real provider — not the `AiCommandPacket` binary header. During the
  coexistence period, both HIL endpoint and uXRCE-DDS path may be active in
  separate build configurations.

---

## 8. Open questions

| Question | Status | Impact |
|---|---|---|
| ~~Should `/wl/in/cmd_body` be `geometry_msgs/Twist` or a custom message?~~ | **Resolved in Phase 3.5:** `rzv2h_chassis_msgs/msg/CmdBody`. Twist has no `jump_trigger` or `posture_mode`. See [interfaces.md](interfaces.md) §3 and [wl_chassis_interfaces.md](wl_chassis_interfaces.md). | — |
| Should CR8 publish `/wl/out/odom` and `/wl/out/motor_state` back to CA55? | **Deferred.** Add as a separate ADR after the RX command path (Option A) is running. | Scope |
| Should `"rpmsg-hil"` HIL endpoint be kept as a compile-time option (`#ifdef WL_HIL_BUILD`) for HIL test builds, or replaced entirely? | Open. | HIL strategy |
| What is the target firmware size budget increase for adding uXRCE-DDS-Client to WL CR8? CR8 SDRAM is 8 MB, shared with OpenAMP. | Open. | Memory sizing |
| Who decides / approves this ADR? | Open. | Process |

---

## 9. uXRCE-DDS profile selection (Phase 3.5)

The CR8 ROS 2 runtime profile is locked in Phase 3.5 to keep the Phase 5
implementation un-relitigated.

**Profile A (chosen).** Direct uXRCE-DDS-Client on CR8 with manual `ucdr_*`
serialisation for `rzv2h_chassis_msgs/CmdBody` and the future
`nav_msgs/Odometry` + `sensor_msgs/JointState` publishers. Memory budget,
executor cadence, allocator policy, QoS, and watchdog are specified in
[wl_chassis_interfaces.md §uXRCE-DDS Option A profile](wl_chassis_interfaces.md#uxrce-dds-option-a-profile-cr8-side).

**Profile B (deferred).** micro-ROS rclc (full rcl/rclc/rmw stack on CR8).
Documented in [cr8_runtime_options.md](cr8_runtime_options.md). Deferral
rationale (executor jitter at 1 kHz, heap allocator audit, IDL toolchain
cross-compile cost) is captured in [wl_chassis_interfaces.md](wl_chassis_interfaces.md#why-uxrce-dds-instead-of-micro-ros-rclc--deferral-rationale).
Profile B remains a viable future migration target once upstream rclc
matures its real-time guarantees and static-allocator story.

The contract type for `/wl/in/cmd_body` is `rzv2h_chassis_msgs/CmdBody`
per the Phase 3.5 naming and arbitration ADRs (recorded in
[wl_chassis_interfaces.md](wl_chassis_interfaces.md)).
