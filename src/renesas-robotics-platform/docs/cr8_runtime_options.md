# CR8 Runtime Options — PX4 path vs WL options

> Scope: which runtime / transport combinations are allowed on CR8, and why
> PX4 keeps its native path while WL is free to choose between two options.
> Docs-only — no decision is locked in for WL.

---

## 1. PX4 path (drone) — invariant

```
PX4 uORB modules
    │
    ▼
PX4 bundled `uxrce_dds_client`
    │  (CDR-serialized uORB ↔ DDS-XRCE messages)
    ▼
OpenAMP/RPMsg ch1 (transport only; bound to /dev/rpmsg1)
    │
    ▼
CA55 CustomXRCEAgent (FastDDS 3.6.1)
    │
    ▼
ROS 2 Jazzy /fmu/* topics (px4_msgs)
```

### Invariant: do **not** wrap PX4 with micro-ROS rclc by default

Reasons:

- PX4 already has its own DDS-XRCE client. Adding rclc duplicates the
  serialization layer.
- PX4's failsafe model assumes the bundled client. Re-routing through rclc
  bypasses internal hooks for heartbeat, time sync, and reconnect.
- The bundled client is upstream-supported across all PX4 platforms; rclc
  on PX4 is not.

### What "PX4 uses uORB + bundled uXRCE-DDS" means in practice

| Item | Value |
|---|---|
| Topic config source of truth | `px4/src/modules/uxrce_dds_client/dds_topics.yaml` |
| Transport on CR8 | `openamp_transport.cpp` → `/dev/rpmsg1` |
| CA55 bridge | `CustomXRCEAgent` (Renesas/eProsima fork) over OpenAMP |
| ROS 2 side | `px4_msgs` (release/1.16) |

These pieces stay upstream-aligned; any change here must keep the PX4 module
boundary intact.

---

## 2. WL path (wheel-legged) — two open options

WL currently uses a custom **HilBridge / RPMsg + FreeRTOS queue** path
(`AiCommandPacket` over a custom RPMsg endpoint — see
`src/app/drivers/hil/HilBridge.h` and `src/app/tasks/ControlTask.h`). This
section describes the two production-direction options that are open for
future work. Neither is selected this round.

### Option A — internal queues + uXRCE-DDS client

CR8 keeps a native FreeRTOS event/topic model internally. A uXRCE-DDS client
adapter sits at the CA55↔CR8 boundary, mirroring the PX4 transport pattern
(but on the WL app, not on PX4).

```
WL app logic (FreeRTOS tasks + queues)
    │
    ▼
WL-side uXRCE-DDS client adapter
    │  (CDR-serialized WL messages)
    ▼
OpenAMP/RPMsg ch1 (future WL — same channel role in a WL build; drone and
                   WL are separate builds and do not share a running ch1
                   instance)
    │
    ▼
CA55 uXRCE-DDS agent (CustomXRCEAgent or equivalent)
    │
    ▼
ROS 2 Jazzy /wl/* topics
```

### Option B — micro-ROS rclc + rmw_microxrcedds

CR8 hosts a micro-ROS rclc node directly. App code uses ROS-shaped pub/sub
and timers via rclc; rmw_microxrcedds_c serializes to DDS-XRCE; transport is
still OpenAMP/RPMsg.

```
WL app logic (rclc nodes, callbacks, timers)
    │
    ▼
rcl / rclc / rmw_microxrcedds_c
    │
    ▼
OpenAMP/RPMsg (future WL)
    │
    ▼
CA55 micro-ROS agent
    │
    ▼
ROS 2 Jazzy /wl/* topics
```

### Trade-off table

| Axis | Option A (queues + uXRCE-DDS client) | Option B (micro-ROS rclc) |
|---|---|---|
| Dependency surface | uXRCE-DDS client only (already familiar from PX4) | rcl + rclc + rmw_microxrcedds_c chain |
| Code size on CR8 | Smaller; transport-only library | Larger; full RMW + executor + introspection layer |
| App ergonomics | Lower-level — app writes pub/sub against the uXRCE client | Higher-level — app writes pub/sub against ROS API on CR8 |
| Real-time guarantees | Easier to reason about (no executor / hidden allocations beyond the client) | rclc executor and rmw layer add allocations and a callback pump; needs careful tuning |
| Alignment with PX4 pattern | Matches PX4 transport pattern (good for shared platform team mental model) | Diverges from PX4 pattern |
| Learning curve | Lower for current team (already supports PX4 client) | Higher (rcl/rclc lifecycle, executor, QoS surface) |
| ROS-style introspection | Topics visible on CA55 ROS 2 graph via the agent | Same on CA55; on CR8 only what rclc exposes (limited compared to a full ROS 2 node) |
| WL current code reuse | Easy — current HilBridge replaced by a uXRCE adapter at the boundary | Larger refactor — app code moves into rclc node callbacks |

### What is **not** in this trade-off

- "Shared uROS interface across PX4 and WL" — see §3.

---

## 3. What "shared uROS interface" means here

A shared **interface** between PX4 and WL is a **DDS topic + message contract
at the CA55↔CR8 boundary** (topic name, QoS, message schema). It is **not** a
forced runtime inside PX4. Specifically:

- PX4 continues to use its bundled uXRCE-DDS client; we never run rclc on
  PX4's CR8 firmware to "share an interface".
- WL chooses Option A or Option B independently. The contract that PX4 and
  WL share is at the *DDS / ROS 2 topic level*, exposed on CA55.

If a topic name or message schema is meant to be common across drone and WL
(e.g. a shared health or diagnostics topic), it is defined in `docs/interfaces.md`
and projects implement publishers/subscribers using whichever CR8 runtime they
have chosen.

---

## 4. Decision status

| Project | Current CR8 runtime | Future direction |
|---|---|---|
| Drone (PX4) | PX4 uORB + bundled uXRCE-DDS client | Unchanged — invariant |
| WL | HilBridge / custom RPMsg + FreeRTOS queue | Open: Option A or Option B |

WL Option A vs B is not decided this round. This doc exists so the trade-off
is on paper before either path is implemented.
