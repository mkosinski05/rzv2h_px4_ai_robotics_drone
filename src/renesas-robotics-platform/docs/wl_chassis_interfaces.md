# WL chassis interfaces — CA55 ↔ CR8 contract

This is the canonical contract for ROS 2 ↔ chassis communication on
wheel-legged (WL) and any future RZ/V2H ground chassis. The message type
on `/wl/in/cmd_body` is `rzv2h_chassis_msgs/CmdBody`; see
[`docs/interfaces.md`](interfaces.md) for the broader platform topic map
and [`docs/wl_transport_decision.md`](wl_transport_decision.md) for the
underlying transport ADR.

> **Status note.** **These are committed Phase 3.5 contracts, not all are
> implemented today.** Phase 3.5 ships the message types, QoS, frames, and
> rates as locked specs. Implementation lands in two phases:
>
> - **Phase 4 (CA55 side)**: `rzv2h_chassis_bridge` ships
>   `cmd_bridge_node` (publishes `/wl/in/cmd_body` from `/cmd_vel`) and
>   `odom_to_tf_node` (broadcasts `odom → base_footprint` from `/odom`).
> - **Phase 5 (CR8 side)**: CR8 uXRCE-DDS client subscribes
>   `/wl/in/cmd_body` and publishes `/odom` + `/joint_states`. Also adds
>   the `base_footprint → base_link` URDF/posture source and the
>   posture/jump intent input source for `cmd_bridge`.
>
> Until Phase 4 lands, only `/cmd_vel` (published by `wl_follower`)
> exists at runtime.

## Architecture summary

```
                    Phase 3.5 (this doc) — bridge V1 scope
                    ─────────────────────────────────────────
  Nav2 / teleop / wl_follower
       └─→ /cmd_vel (geometry_msgs/Twist)
                ─→  cmd_bridge (CA55, Phase 4 impl)
                       │
                       ├ linear_x_mps   ← twist.linear.x
                       ├ angular_z_radps ← twist.angular.z (REP-103 sign)
                       ├ posture_mode    = 0 (UNCHANGED)
                       ├ jump_sequence   = 0 (no jump)
                       └ source_stamp_ms = monotonic now
                       │
                       └→ /wl/in/cmd_body
                             (rzv2h_chassis_msgs/CmdBody)
                                    │
                                    └→ CR8 (uXRCE-DDS)
```

CR8 is the **single subscriber** for `/wl/in/cmd_body`. The CA55-side
`cmd_bridge` is the **single publisher**. Arbitration between Nav2,
teleop, the follower, and any future intent source happens on CA55, where
rosbag2 and standard tooling can debug it.

## Topic table

| Topic | Type | Direction (publisher → subscriber) | Rate | Reliability | Durability | History/Depth | Frame |
|---|---|---|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | CA55 ecosystem (Nav2 / teleop / `wl_follower`) → CA55 `cmd_bridge` | event-driven (≤50 Hz) | RELIABLE | VOLATILE | KEEP_LAST / 10 | body (REP-103) |
| `/wl/in/cmd_body` | `rzv2h_chassis_msgs/CmdBody` | CA55 `cmd_bridge` → CR8 | 50 Hz | RELIABLE | TRANSIENT_LOCAL | KEEP_LAST / 1 | body |
| `/odom` | `nav_msgs/Odometry` | CR8 → CA55 (Nav2, RViz2) | 50 Hz | RELIABLE | VOLATILE | KEEP_LAST / 10 | `header.frame_id="odom"`, `child_frame_id="base_footprint"` |
| `/joint_states` | `sensor_msgs/JointState` | CR8 → CA55 (`robot_state_publisher`, RViz2) | 50 Hz | RELIABLE | VOLATILE | KEEP_LAST / 10 | n/a (joint name keyed) |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | CR8 + CA55 nodes → diagnostic_aggregator | 1 Hz | RELIABLE | VOLATILE | KEEP_LAST / 10 | n/a |
| `/tf` | `tf2_msgs/TFMessage` | **CA55 only** — `odom_to_tf` bridge (`odom → base_footprint`, derived from `/odom`) + `robot_state_publisher` (joint→link transforms, derived from `/joint_states` + URDF) | 50 Hz (`odom → base_footprint`), ≤50 Hz (joint transforms) | RELIABLE | VOLATILE | KEEP_LAST / 100 | per-transform |
| `/tf_static` | `tf2_msgs/TFMessage` | **CA55 only** — Phase 5A: opt-in `static_transform_publisher` (`base_footprint → base_link`, `enable_base_footprint_tf=true`); Phase 5B: `robot_state_publisher` (URDF static links) | 1× at startup | RELIABLE | **TRANSIENT_LOCAL** | KEEP_LAST / 1 | per-transform |

### CR8 does NOT publish `/tf` or `/tf_static` directly

CR8 emits raw `/odom` (Odometry message) with
`header.frame_id="odom"` and `child_frame_id="base_footprint"`. A CA55
bridge node (`odom_to_tf`) projects `odom.pose` to planar (x, y, yaw —
z and roll/pitch forced to zero) and broadcasts a `tf2_msgs/TFMessage`
on `/tf` as `odom → base_footprint`. `robot_state_publisher` on CA55
reads the URDF + `/joint_states` and publishes all joint-derived
transforms below `base_link` (and, on fixed-posture builds, the static
`base_footprint → base_link` transform on `/tf_static`).

This separation keeps CR8's wire contract small and lets standard ROS 2
tooling own the transform tree. See
[coordinate_frames.md](coordinate_frames.md) for the full frame tree
and broadcaster ownership table; **Nav2 `robot_base_frame =
base_footprint`**, not `base_link`.

### QoS rationale

- **`/cmd_vel` RELIABLE**: matches ROS 2 system defaults so Nav2 /
  `teleop_twist_keyboard` / `rqt_robot_steering` subscribe without QoS
  mismatch warnings.
- **`/wl/in/cmd_body` BEST_EFFORT depth-1**: latest-wins. Stale-command
  safety on CR8 comes from the **local-receive-tick watchdog** described
  below — NOT from DDS reliability. A DDS RELIABLE QoS would queue stale
  commands, which is the opposite of what a safety watchdog wants.
- **`/tf_static` TRANSIENT_LOCAL**: late-joining subscribers (RViz2,
  Nav2) launched after `robot_state_publisher` must still receive the
  URDF transforms without restarting the publisher.
- **`/diagnostics` RELIABLE 1 Hz**: low rate, dropping is unacceptable
  because the aggregator may downgrade the system status if statuses
  go missing.

## Posture / jump intent input — out of scope for Phase 3.5

A future section will define the source (service vs topic, schema) when
the posture/jump intent input is added to the `cmd_bridge` node in
Phase 5 (an extension of the Phase 4 bridge V1). Phase 4 bridge V1
forwards only `/cmd_vel` and sets `posture_mode = POSTURE_UNCHANGED`,
`jump_sequence = 0`.

`/cmd_intent` was considered as a `CmdBody`-typed topic but rejected: a
CmdBody whose velocity fields are zero but whose posture/jump fields are
set is semantically ambiguous on the wire — receivers cannot distinguish
"intent only" from "stop and also change posture". When intent input is
introduced in Phase 5, it will use a different message type (or a service)
to keep the wire-level semantics unambiguous.

## Chassis heartbeat / watchdog state

Reported through `/diagnostics`, NOT a dedicated topic.

CR8 emits a `diagnostic_msgs/DiagnosticStatus` entry inside the periodic
`/diagnostics` DiagnosticArray:

| Field | Value |
|---|---|
| `name` | `"chassis_heartbeat"` |
| `hardware_id` | `"rzv2h-cr8"` (or product-specific equivalent) |
| `level` | `OK` while the 1 kHz control loop is healthy. `WARN` on overrun. `ERROR` on stale command. `STALE` when no CmdBody has arrived within the CR8 local-tick watchdog window. |
| `values[]` | key/value pairs for: control-loop period (ms), stale-command age from local-tick watchdog (ms), overrun count, loop iteration count |
| `message` | short human-readable summary |

A dedicated `/chassis/watchdog` topic was considered for Phase 3.5 but
rejected: locking a new topic + new message type for a single bit of
state when `/diagnostics` already exists violates the "minimal contract"
principle. If a higher-rate dedicated heartbeat is needed later, define
it in a future phase with exactly one message type.

## CR8 stale-command watchdog rule

CR8 records `t_local_rx` (its local monotonic tick) when each CmdBody
arrives. Stale-command timeout fires when

```
(now_local_tick - t_local_rx) > T_watchdog
```

`source_stamp_ms` (the CA55 publish-side monotonic clock embedded in the
message) is recorded **for log / telemetry only** and MUST NOT be
substituted for `t_local_rx`. Rationale: CA55 and CR8 monotonic clocks
are not synchronised. Using `source_stamp_ms` for watchdog would misfire
on any CA55 clock jump (NTP step, container restart, process re-launch).

A future product that adds explicit cross-core clock sync may revisit
this rule — but the Phase 3.5 contract is local-tick-only.

### Rollover-safe subtraction for `source_stamp_ms`

`source_stamp_ms` is `uint32` and wraps after ~49.7 days. For latency
telemetry that subtracts it from a local CA55 timestamp:

```c
uint32_t now_ms       = /* CA55 monotonic ms */;
uint32_t age_ms       = (uint32_t)(now_ms - source_stamp_ms);
// age_ms is correct across one wrap as long as the true age is < 2^32 ms.
```

Do NOT use signed subtraction or comparison; the wraparound makes signed
math undefined.

## CmdBody ↔ AiCommandPacket migration table

**This is NOT a lossless wire-format swap.** The jump field is an
intentional semantic upgrade and the timestamp field's role is narrowed.

| AiCommandPacket field | CmdBody field | Migration type | CR8 code change at Phase 5 |
|---|---|---|---|
| `linear_x` (float, m/s) | `linear_x_mps` | preserve 1:1 | none |
| `angular_z` (float, rad/s) | `angular_z_radps` | preserve 1:1 (REP-103 sign already used today) | none |
| `jump_trigger` (uint8, level/edge) | `jump_sequence` (uint32, counter) | **semantic upgrade** | replace rising-edge detector with **counter-diff dedup**; implement **suppress-first-sample** on boot/reconnect (see CmdBody.msg); store `last_jump_sequence` |
| `timestamp_ms` (uint32 monotonic) | `source_stamp_ms` (uint32 monotonic) | preserve wire shape; **role narrowed** | stop using publisher stamp for stale-command watchdog; stamp arrival with local tick and compare against local now |
| — | `posture_mode` (uint8 enum) | new field | bridge V1 sets 0; CR8 must handle `POSTURE_UNCHANGED` + unsupported values deterministically (ignore unsupported as if UNCHANGED) |

## Phase 4 CA55 bridge contract

The `rzv2h_chassis_bridge` package (Phase 4) ships two CA55-side nodes
that realise the contracts above. Specs below are normative — a Phase 4
implementer should not need any planning file or chat history to
implement them.

### `cmd_bridge_node`

| Aspect | Value |
|---|---|
| Subscribes | `/cmd_vel` (`geometry_msgs/Twist`), QoS = RELIABLE VOLATILE KEEP_LAST(10) (system defaults) |
| Publishes | `/wl/in/cmd_body` (`rzv2h_chassis_msgs/CmdBody`), QoS = BEST_EFFORT VOLATILE KEEP_LAST(1) |
| Tick rate | 50 Hz wall timer (`publish_rate_hz` param, default 50) |
| Stale threshold | `stale_timeout_ms` param, **default 200 ms** |
| On fresh `/cmd_vel` (within `stale_timeout_ms` of last received) | Publish CmdBody with `linear_x_mps = twist.linear.x`, `angular_z_radps = twist.angular.z`. |
| On stale (no `/cmd_vel` for > `stale_timeout_ms`) | Publish CmdBody with `linear_x_mps = 0`, `angular_z_radps = 0`. Continue ticking at 50 Hz (latched-stop). |
| On NaN / Inf in any Twist field (`linear.{x,y,z}` or `angular.{x,y,z}`) | **Immediate safe-stop.** Do NOT refresh `last_cmd_ms`. From the very next `tick()` onwards, output `linear_x_mps = 0` and `angular_z_radps = 0` regardless of stale window. Recover only when a new valid (all-finite) Twist arrives. Throttled `RCLCPP_WARN` (≤1 Hz). |
| Bridge V1 fields (always) | `posture_mode = POSTURE_UNCHANGED (0)`, `jump_sequence = 0`. Phase 5 adds the intent input source. |
| `source_stamp_ms` | CA55 monotonic clock from `std::chrono::steady_clock::now()`, milliseconds, **cast to `uint32` (intentional modulo 2^32 truncation matching the `CmdBody.msg` rollover-safe subtraction contract)**. Wall-clock leakage is forbidden. |
| Failsafe layer 1 (upstream `/cmd_vel` dies) | `cmd_bridge` stale-input detector zeroes velocity after `stale_timeout_ms`. |
| Failsafe layer 2 (`cmd_bridge` itself dies) | CR8 local-receive-tick watchdog (see [CR8 stale-command watchdog rule](#cr8-stale-command-watchdog-rule), default `T_watchdog = 100 ms`). |

**Publisher-rate contract.** Sustained motion requires upstream
`/cmd_vel` publish rate ≥ 10 Hz; recommended 20 Hz. Nav2,
`teleop_twist_keyboard`, and `rqt_robot_steering` meet this by default.
A one-shot publisher (`ros2 topic pub --once`) produces a ~`stale_timeout_ms`
pulse of commanded motion at the bridge output, then auto-zeroes — this
is intentional safety behaviour, not a bug.

**Param validation.** Constructor must enforce `publish_rate_hz > 0`,
`stale_timeout_ms > 0`, and `stale_timeout_ms ≥ 2 × (1000.0 /
publish_rate_hz)` (the stale window must cover at least two publish
ticks; use floating-point division to avoid integer-truncation
ambiguity). Violations: `RCLCPP_FATAL` + throw on the first two, clamp +
`RCLCPP_ERROR` on the third.

**Configurable topic names** (recommended, not strictly required): expose
`cmd_vel_topic` (default `/cmd_vel`) and `cmd_body_topic` (default
`/wl/in/cmd_body`) so a future non-WL ground chassis can remap without
code edits.

### `odom_to_tf_node`

| Aspect | Value |
|---|---|
| Subscribes | `/odom` (`nav_msgs/Odometry`), QoS = RELIABLE VOLATILE KEEP_LAST(10) |
| Broadcasts | `tf2_ros::TransformBroadcaster` → `/tf` |
| Transform | `parent_frame_id = odom_frame_id` (default `"odom"`), `child_frame_id = base_frame_id` (default `"base_footprint"`). Broadcasts **only** `odom → base_footprint`. |
| Does NOT broadcast | `base_footprint → base_link` — that's URDF static (fixed posture) or a future posture node (Phase 5+). |
| Rate | Event-driven: broadcast on every received Odometry message that passes validation. |
| Planar projection (`project_to_planar` param, default true) | x, y as-is; z forced to 0; rotation = yaw-only quaternion extracted from full input orientation. With `false`: pass full orientation through (unit-test mode only). |
| Frame validation | `msg.header.frame_id != odom_frame_id` → **drop** + throttled `RCLCPP_WARN`. `msg.child_frame_id != base_frame_id` → **drop** + throttled `RCLCPP_WARN`. |
| Invalid-data validation | Any of `pose.pose.position.{x,y,z}` non-finite → drop + WARN. Any of `pose.pose.orientation.{x,y,z,w}` non-finite → drop + WARN. Quaternion norm zero or near-zero (`< 1e-6`) → drop + WARN. Computed quaternion norm non-finite (covers finite-but-huge components like 1e308 that overflow on squaring) → drop + WARN. Mildly unnormalised quaternion (`|q| - 1| > 0.05`) → continue + throttled INFO; the node normalises internally. |
| WARN throttle | ≤1 Hz via `RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, …)`. |

**Configurable topic name** (recommended): expose `odom_topic` (default
`/odom`) for non-WL reuse.

### Failure-mode summary table

Both failsafe layers are required; removing either creates an unsafe gap.

| Failure | Symptom | Layer that catches it | Latency to motors-stop |
|---|---|---|---|
| Upstream `/cmd_vel` publisher dies while commanding motion (Nav2 crash, teleop dropout, network drop) | DDS subscriber stops getting `/cmd_vel`; `cmd_bridge` still alive | `cmd_bridge` stale-input detector (Phase 4) | `stale_timeout_ms` (default 200 ms) |
| `cmd_bridge` itself dies (segfault, OOM-killed, node not restarted) | `/wl/in/cmd_body` publication stops entirely | CR8 local-receive-tick watchdog (CR8 firmware) | `T_watchdog` (default 100 ms on CR8) |

## uXRCE-DDS Option A profile (CR8 side)

Phase 3.5 spec; CR8 firmware lands in Phase 5. This documents the target
shape so Phase 5 doesn't relitigate it.

| Aspect | Spec |
|---|---|
| Transport | OpenAMP/RPMsg channel 1 (`rpmsg-service-1`); no new RPMsg channel |
| Memory budget | Static pool, sized to ≤ 1 publisher + ≤ 2 subscribers + headroom for 3 in-flight messages of the largest type. No `pvPortMalloc` after init. |
| Executor cadence | Decoupled from the 1 kHz control task. uXRCE executor runs at 50 Hz on its own FreeRTOS task. The control task reads the latest CmdBody from a single-element mailbox written by the uXRCE callback; it does NOT call into uXRCE itself. |
| Allocator strategy | Static pool only. Compile-time size set by message count × max message size, verified by `xPortGetFreeHeapSize()` instrumentation at boot. |
| QoS | Match per-topic spec in the table above. `/wl/in/cmd_body` BEST_EFFORT KeepLast(1); `/odom` and `/joint_states` RELIABLE KeepLast(10). |
| Watchdog timeout `T_watchdog` | 100 ms default. If no CmdBody arrives within `T_watchdog`, control task transitions to STALE state, zeroes commanded velocity, and the diagnostic_status level transitions OK → STALE. |
| Reconnect semantics | On uXRCE session loss, CR8 must reset its `last_jump_sequence` to "uninitialised" so the **suppress-first-sample** rule re-applies after reconnect. |

### Why uXRCE-DDS instead of micro-ROS rclc — deferral rationale

micro-ROS rclc would give us a full RMW/rcl/rclc stack on CR8 with
proper QoS, types, and timer semantics. We do not adopt it now because:

- **Executor jitter at 1 kHz**: rclc's executor is single-threaded and
  doesn't yet have hard real-time guarantees. Running it alongside the
  1 kHz control loop risks priority inversion unless we carefully pin
  tasks and audit allocator calls. The Phase 3.5 contract is a 50 Hz
  command stream, which uXRCE-DDS bridges trivially with a dedicated
  callback thread.
- **Heap allocator**: rclc/rcl/rcutils allocate during init and at
  certain operations (e.g. growing message arrays). CR8's static-mem
  posture is strict (see `docs/cr8_runtime_options.md`); auditing every
  alloc path is a multi-week effort.
- **Static-mem profile cost**: building rclc with `rclc_*` static
  variants and `rmw_microxrcedds_c` static memory requires custom
  toolchain integration; we'd inherit a non-trivial maintenance surface.
- **Type-system overhead**: rclc generates message bindings from `.msg`
  files via `rosidl_*` packages; we'd need to build the IDL toolchain
  for CR8 cross-compilation. uXRCE-DDS lets us declare the wire format
  manually with `ucdr_serialize_*` and skip the IDL toolchain.

The rclc path is documented as **Profile B** in
[`cr8_runtime_options.md`](cr8_runtime_options.md) and remains a viable
future migration once the executor and allocator concerns are resolved
upstream. For Phase 3.5–5, Profile A (uXRCE-DDS direct, manual ucdr
serialisation) is the chosen path.

## Phase 5A CA55 static TF completion

Phase 5A ships an opt-in `base_footprint → base_link` static TF capability
in `chassis_bridge.launch.py` to close B4 for standing-posture bring-up
before the Phase 5B URDF + `robot_state_publisher` path is available.

| Launch arg | Default | Notes |
|---|---|---|
| `enable_base_footprint_tf` | `false` | Set `true` for standing-posture bring-up only. Disable when `robot_state_publisher` with URDF fixed joint is active. |
| `base_link_z_offset` | `0.3` | Standing height in metres (WL approximation — **chassis-specific, NOT a platform constant**). |
| `use_ros_now_stamp` | `false` | Bring-up workaround — overrides TF broadcast timestamp with CA55 clock only. See limitations below. |

**`use_ros_now_stamp` scope and limitations.** This param overrides only the
`/tf` broadcast timestamp from `odom_to_tf_node`. It does **NOT** fix
`/odom.header.stamp` or `/joint_states.header.stamp`. Consequently:

- RViz2 TF visualization works (TF has valid CA55 stamp).
- Nav2 EKF, rosbag2, and `/joint_states` consumers remain **unsupported**
  until Phase 5B CR8 clock sync (`clock_settime` RPC) is implemented.

Set `use_ros_now_stamp=false` in production (Phase 5B+) once CR8 clock sync
is working.

## Phase 5A CR8 uXRCE-DDS implementation guide

This section specifies the CR8-side implementation so the Phase 5B team can
implement without ambiguity. **This is a Phase 5A spec — no CR8 firmware code
ships in Phase 5A.** CR8 firmware implementation lands in Phase 5B
(wheel_legged_robot repo).

### FreeRTOS task model

```
FreeRTOS tasks:
  ControlTask  — 1 kHz, priority HIGH
    reads cmd from velocity mailbox (non-blocking peek, 0 timeout)
    zeros velocity if (now_tick - cmd_rx_tick) > T_watchdog
    drains jump event queue (xQueueReceive, fires actuator exactly once)
  UxrceDdsTask — 100 Hz, priority LOW (below ControlTask)
    uxr_run_session_time → dispatches subscriber callbacks
    publishes /odom + /joint_states at 50 Hz internal timer
```

**Critical design invariant**: UxrceDdsTask runs at LOW priority so a stall
in XRCE transport backpressure (e.g. RPMsg buffer full) only blocks the LOW
task, never the HIGH-priority 1 kHz ControlTask.

### FreeRTOS two-queue command design

CR8 uses **two separate queues** for the persistent velocity state and
one-shot jump events. They must NOT be combined.

```c
// ─── Velocity mailbox ────────────────────────────────────────────────────
// CmdBody_t is ABI-generated from CmdBody.msg — no extra runtime fields.
// All runtime-only state lives in CmdMailboxEntry_t (never in CmdBody_t).
typedef struct {
    CmdBody_t  cmd;        // ABI-generated; do NOT add fields here
    TickType_t rx_tick;    // local monotonic tick at receive time
    // TickType_t must be 32-bit: configUSE_16_BIT_TICKS=0 required.
    // Enforce with: static_assert(sizeof(TickType_t) == 4, "need 32-bit ticks");
    // Unsigned subtraction (xTaskGetTickCount() - rx_tick) is rollover-safe.
} CmdMailboxEntry_t;

typedef uint8_t JumpEvent_t;   // 1 = fire jump; 0 unused

static QueueHandle_t g_cmd_mailbox = NULL;   // depth-1, xQueuePeek (non-consuming)
static QueueHandle_t g_jump_queue  = NULL;   // depth-1, xQueueReceive (consuming)

// ─── UxrceDdsTask init ───────────────────────────────────────────────────
g_cmd_mailbox = xQueueCreate(1, sizeof(CmdMailboxEntry_t));
g_jump_queue  = xQueueCreate(1, sizeof(JumpEvent_t));

// ─── jump_sequence dedup state ───────────────────────────────────────────
static bool     g_jump_seq_initialized = false;
static uint32_t g_last_jump_seq        = 0;

// ─── UxrceDdsTask: CmdBody subscriber callback ───────────────────────────
CmdMailboxEntry_t entry = {0};
uxr_deserialize_CmdBody(stream, &entry.cmd);
entry.rx_tick = xTaskGetTickCount();         // local tick, NOT source_stamp_ms
xQueueOverwrite(g_cmd_mailbox, &entry);      // atomic latest-wins velocity update

// jump_sequence: suppress-first-sample dedup rule
if (!g_jump_seq_initialized) {
    g_last_jump_seq = entry.cmd.jump_sequence;
    g_jump_seq_initialized = true;
    // do NOT fire jump on first sample after boot/reconnect
} else if (entry.cmd.jump_sequence != 0 &&
           entry.cmd.jump_sequence != g_last_jump_seq) {
    JumpEvent_t evt = 1;
    xQueueOverwrite(g_jump_queue, &evt);     // intentional coalescing: depth-1
    g_last_jump_seq = entry.cmd.jump_sequence;
}

// On XRCE session loss (agent disconnect detected):
//   g_jump_seq_initialized = false;   // reset dedup — next msg is first-sample
//   xQueueReset(g_jump_queue);        // discard unfired stale jump
//   // g_cmd_mailbox is NOT reset — ControlTask watchdog zeroes velocity on stale.

// ─── ControlTask (1 kHz): consume velocity ───────────────────────────────
CmdMailboxEntry_t entry = {0};
float cmd_linear_x = 0.0f, cmd_angular_z = 0.0f;
if (xQueuePeek(g_cmd_mailbox, &entry, 0) == pdTRUE) {
    if ((xTaskGetTickCount() - entry.rx_tick) <= pdMS_TO_TICKS(T_WATCHDOG_MS)) {
        cmd_linear_x  = entry.cmd.linear_x_mps;
        cmd_angular_z = entry.cmd.angular_z_radps;
    }
    // else: stale — leave at 0.0f (watchdog fired)
}
// if queue empty (boot): 0.0f by default

// ─── ControlTask (1 kHz): consume jump one-shot ──────────────────────────
JumpEvent_t evt = 0;
if (xQueueReceive(g_jump_queue, &evt, 0) == pdTRUE && evt) {
    fire_jump_actuator();  // xQueueReceive removes item — fires exactly once
}
```

**Why separate queues.** Velocity is persistent: the same value must be
readable on every control tick until a newer one arrives (`xQueuePeek` —
non-consuming). Jump is a one-shot: it must be consumed exactly once
(`xQueueReceive` — consuming). Combining them would force an architectural
compromise.

**Intentional coalescing.** The jump queue is depth-1 with `xQueueOverwrite`.
If two distinct `jump_sequence` values arrive before ControlTask runs (e.g.
during an RPMsg burst), the second overwrites the first. Only the most recent
jump intent is delivered. If at-least-once delivery of every jump is required
in a future product, increase queue depth and replace `xQueueOverwrite` with a
non-overwriting enqueue.

**CR8 build verification required before Phase 5B commit:**
```c
// In CmdMailboxEntry_t definition:
static_assert(sizeof(TickType_t) == 4, "CmdMailboxEntry_t requires 32-bit TickType_t "
              "(set configUSE_16_BIT_TICKS=0 in FreeRTOSConfig.h)");
```

### Memory layout (static — no pvPortMalloc in runtime)

| Buffer | Size | Rationale |
|---|---|---|
| TX client buffer | 1024 bytes (initial target) | Must be ≥ largest assembled message. **Subject to measured-size verification gate (see below).** |
| RX client buffer | 128 bytes | CmdBody CDR ≈ 20 bytes (PROVISIONAL); generous margin. |
| XRCE stream history | BEST_EFFORT × 1 depth-1 (sub); RELIABLE × 1 depth-2 (pubs) | Separate stream types — see XRCE vs DDS QoS table. |
| String buffers (JointState name[]) | Static backing for 6 × 25 chars | Pre-allocated once at task start; no heap. |
| Float64 arrays (JointState pos/vel) | Static backing for 6 elements × 2 arrays | Same pattern. |

**CDR size estimates (PROVISIONAL — must verify on CR8 prototype before finalising):**

| Message | Est. CDR size | Notes |
|---|---|---|
| `rzv2h_chassis_msgs/CmdBody` | ≈ 20 bytes | uint32(4) + float32(4) + float32(4) + uint8(1)+pad(3) + uint32(4) = 20B |
| `nav_msgs/Odometry` | ≈ 716 bytes | Header + child_frame_id("base_footprint") + PoseWithCovariance(344) + TwistWithCovariance(336) |
| `sensor_msgs/JointState` (6 joints, effort empty) | ≈ 237 bytes | Header + 6 name strings (avg 22 chars) + pos float64[6] + vel float64[6] + effort empty(4B length only) |

**Phase 5B implementation gate — CDR sizes must be verified before finalising buffer constants:**
1. On first CR8 prototype, instrument the serialization path to print actual
   serialized byte counts for each message type.
2. Record measured sizes in a comment at the top of the CR8 XRCE buffer
   config header.
3. Set TX buffer = `max(measured_sizes) + XRCE_overhead + fragmentation_metadata`.
4. If any measured size exceeds 1024 bytes, resize before production.

RPMsg MTU is 496 bytes (512 − 16 byte header). XRCE handles fragmentation
above MTU transparently. **TX buffer must be ≥ the largest assembled message,
NOT ≥ MTU.** Fragmentation is at the XRCE layer, not the application.

### XRCE stream type vs DDS QoS

These are two separate parameters at different protocol layers. Do NOT confuse them.

| Layer | Topic | XRCE stream type | DDS QoS Reliability |
|---|---|---|---|
| Transport (XRCE) | `/wl/in/cmd_body` subscriber | `UXR_BEST_EFFORT_STREAM` | n/a (DDS QoS set separately) |
| Transport (XRCE) | `/odom` publisher | `UXR_RELIABLE_STREAM` | n/a |
| Transport (XRCE) | `/joint_states` publisher | `UXR_RELIABLE_STREAM` | n/a |
| DDS QoS | `/wl/in/cmd_body` | n/a | BEST_EFFORT — latest-wins, no queue |
| DDS QoS | `/odom` | n/a | RELIABLE, depth 10 |
| DDS QoS | `/joint_states` | n/a | RELIABLE, depth 10 |

`UXR_RELIABLE_STREAM` for `/odom` and `/joint_states` means XRCE retransmits
if RPMsg drops a fragment — essential for high-frequency RELIABLE messages
traversing a lossy IPC channel. `UXR_BEST_EFFORT_STREAM` for the subscriber
matches the DDS BEST_EFFORT intent: latest-wins with no queued history.

### CR8 publisher contracts

**`/odom` (50 Hz, RELIABLE):**
```
header.frame_id   = "odom"
child_frame_id    = "base_footprint"   ← REQUIRED; odom_to_tf_node drops on mismatch
header.stamp      = CA55-synced ROS time (see header timestamp contract below)
pose.pose.position.{x,y,z}  from differential-drive + IMU integration
pose.pose.orientation        quaternion from yaw integration
pose.covariance              set non-zero diagonal; do not leave all zeros (EKF needs this)
```

**`/joint_states` (50 Hz, RELIABLE):**
```
header.stamp = CA55-synced ROS time
name[]     = exactly: ["left_front_joint_link",  "left_back_joint_link",
                        "right_front_joint_link", "right_back_joint_link",
                        "left_wheel_joint_link",  "right_wheel_joint_link"]
             Order must be stable across publishes (robot_state_publisher is order-sensitive).
position[] = encoder angles in radians (6 elements)
velocity[] = angular velocities in rad/s (6 elements)
effort[]   = leave EMPTY (size=0, 4-byte CDR length field only).
             Do NOT allocate a 6-element effort array if torque sensing is unavailable.
```

**Passive joints** (`left_l1_joint_link`, `left_l3_joint_link`, `left_l4_joint_link`,
`right_l1_joint_link`, `right_l3_joint_link`, `right_l4_joint_link`): 5-bar linkage joints.
CR8 does NOT publish them in Phase 5A/B. The Phase 5B URDF update declares them as `fixed`
joints at the **measured standing-pose angles** (NOT zero — zero is NOT the standing
configuration; wrong angle causes incorrect FK in RViz2 even at standing pose). The measured
angles must come from the physical robot in standing posture and be hard-coded in the URDF.
`robot_state_publisher` broadcasts these from the URDF without `/joint_states` entries.

**Phase 5A/B visualization limitation.** Fixed passive joint angles are a
standing-pose RViz2 approximation only:
- MoveIt 2 motion planning: **UNSUPPORTED** until Phase 6 (FK not accurate off standing pose).
- Crouch/stand RViz2 animation: **UNSUPPORTED** — passive joints appear frozen.
- Nav2 costmap: **unaffected** (costmap uses `base_footprint`, not passive joint transforms).

### Header timestamp contract

CR8 has no wall clock by default. Standard ROS messages use
`builtin_interfaces/Time` (sec + nanosec from ROS time epoch). Mismatch
causes `tf2::LookupException` in Nav2.

**Mandatory procedure for Phase 5B:**
1. On CR8 boot, `UxrceDdsTask` calls the `clock_settime` RPC over RPMsg channel 0
   to synchronise CR8's POSIX `CLOCK_REALTIME` from CA55 wall time.
   **Before implementing, verify** that the CR8 RPC client and CA55 RPC server
   (product-repo source files; exact paths vary by product) have a
   `clock_settime`-style endpoint — i.e. a write-side RPC that sets CR8's
   POSIX `CLOCK_REALTIME` from CA55. If only read-side endpoints
   (`gettimeofday` / `clock_gettime`) exist, add the `clock_settime` endpoint
   following the existing RPC stub pattern in `rpc_protocol.h`.
2. CR8 fills `header.stamp.sec` and `header.stamp.nanosec` from
   `clock_gettime(CLOCK_REALTIME)`.
3. Re-sync at ≥ 1 Hz (`gettimeofday` RPC round-trip) to compensate CR8 clock drift.

**Failure mode for time sync:**
- If `clock_settime` RPC fails on CR8 boot (CA55 agent not ready, RPC timeout):
  CR8 MUST retry with backoff (e.g. 5 retries × 200 ms, logged via RTT).
- After all retries fail, CR8 MUST NOT publish `/odom` or `/joint_states` with
  `header.stamp=0` (epoch) — stamp=0 causes `tf2::LookupException` in Nav2
  and corrupts rosbag2 timeline. CR8 must stay silent on these topics and log
  the failure.

**CA55-side bring-up workaround** (Phase 5A only):
The `use_ros_now_stamp=true` param in `odom_to_tf_node` restamps the TF
broadcast with the CA55 clock. It does NOT fix `/odom.header.stamp`. Use
it only for Phase 5A TF/RViz bring-up before Phase 5B clock sync lands.

### `/diagnostics` — deferred to Phase 5B

The Phase 3.5 contract specifies a `DiagnosticArray` publisher on CR8 with a
`chassis_heartbeat` DiagnosticStatus entry (deferred from Phase 5A). The
`diagnostic_msgs` IDL generation and publisher add build complexity beyond
Phase 5A scope.

**Phase 5B DiagnosticStatus schema (for Phase 5B implementers):**

| Field | Value |
|---|---|
| `name` | `"chassis_heartbeat"` |
| `hardware_id` | `"rzv2h-cr8"` |
| `level` | OK (0): 1 kHz loop healthy, cmd within T_watchdog; WARN (1): loop overrun OR stale cmd approaching; ERROR (2): stale cmd timeout fired, motors zeroed; STALE (3): no cmd since boot |
| `values[]` | `loop_period_us`, `stale_cmd_age_ms`, `overrun_count` |

Phase 5B adds the `DiagnosticArray` publisher at 1 Hz carrying the above entry.

## Cross-references

- [interfaces.md](interfaces.md) — the broader platform topic map
- [coordinate_frames.md](coordinate_frames.md) — REP-105 frame tree
- [ros2_ecosystem_compat.md](ros2_ecosystem_compat.md) — Nav2 / MoveIt 2 /
  RViz2 / rosbag2 readiness
- [wl_transport_decision.md](wl_transport_decision.md) — the underlying
  RPMsg / uXRCE-DDS transport ADR
- [cr8_runtime_options.md](cr8_runtime_options.md) — Profile A vs B
  discussion
- [package-ownership.md](package-ownership.md) — `rzv2h_chassis_msgs`
  ownership
- [adr/003-cmdbody-abi-evolution.md](adr/003-cmdbody-abi-evolution.md) —
  ADR-003 `CmdBody` ABI evolution rules (no reorder/rename/remove/silent
  append; breaking changes → `CmdBodyV2`; coordinated rebuild required;
  rosbag2 cross-version replay unsupported)
- ADR-001 (`rzv2h_chassis_msgs` naming + scope) and ADR-002 (CA55 fan-in
  bridge; CR8 single subscriber) are reflected as prose in
  [interfaces.md](interfaces.md) and this document; formal `adr/001`,
  `adr/002` records can be added if needed.
