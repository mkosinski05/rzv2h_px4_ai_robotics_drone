# HIL / HITL and Real-Hardware Flow — rzv2h-platform

> Scope: describes how the same CR8 application logic runs in two modes —
> **HIL/HITL** (Hardware-in-the-Loop, with simulated sensors and out-of-loop motor
> taps) and **Real-Hardware Run** (real Renesas-FSP sensor drivers and real
> CANFD/PWM actuator outputs). Covers role names; does **not** define committed
> C++ APIs.
>
> SITL is intentionally out of scope for this round.

---

## 1. Why two modes share the same CR8 application

The CR8 app logic (controllers, state machines, watchdog) is the same artifact
in both modes. Only the **sensor provider** and the **actuator backend**
underneath it change. Keeping these as substitutable *roles* lets us:

- Run real CR8 firmware on the board with simulated sensor data (HIL).
- Capture or analyze motor commands on a host PC without driving real actuators.
- Swap in real FSP drivers and real CANFD/PWM outputs for real-hardware runs
  without touching the controller code.

The substitution boundary is **conceptual** — there is no `ISensorProvider` /
`IActuatorBackend` C++ API committed this round. The patterns below are role
definitions that projects can implement independently.

---

## 2. Role definitions (conceptual, NOT a committed API)

> The pseudo-snippets in this section are illustrative. They are **conceptual
> roles only**, not committed interfaces. PX4 already has its own component
> model (uORB modules) and is described separately in §5.

### 2.1 `sensor_provider` role

A component that publishes sensor data into the CR8 app's native event/topic
model (FreeRTOS queue, uORB, or other in-process bus — project's choice).

| Variant | When | Source |
|---|---|---|
| `simulated_sensor_provider` | HIL/HITL | Data injected from CA55 or host PC over OpenAMP/RPMsg transport |
| `real_fsp_sensor_provider` | Real hardware | Renesas FSP drivers — IMU on SPI, encoders, ADC, CAN feedback |
| `replay_sensor_provider` (future) | Regression / replay | File-backed; replays a captured run deterministically |

**Contract requirement**: simulated and replay variants MUST publish the same
logical contract (units, frame, sample rate, message schema) as the real
variant. A mismatch in units or frame convention is a safety bug.

### 2.2 `actuator_backend` role

A component that consumes motor/actuator commands from the CR8 app and either
drives real hardware, taps the commands for host analysis, or both.

| Variant | When | Output |
|---|---|---|
| `canfd_motor_backend` | Real hardware | CANFD MIT-mode frames to motor drivers (e.g. CyberGear, Gim6010) |
| `pwm_motor_backend` | Real hardware | PWM/ESC outputs |
| `host_analyzer_tap` | HIL or instrumented bench | Read-only mirror of commands over UART/Ethernet to a host scope / capture tool |

**Safety rule**: `host_analyzer_tap` is **never** in the hard-realtime feedback
loop. It is a read-only sink. The control loop must close inside CR8 even when
no analyzer is connected.

### 2.3 `transport_adapter` role

A component that carries CA55↔CR8 messages over OpenAMP/RPMsg. Recall that
OpenAMP/RPMsg is **transport**, not a topic system.

| Variant | Used by | Notes |
|---|---|---|
| PX4 bundled uXRCE-DDS client | Drone (PX4) | Bound to `/dev/rpmsg1` (ch1). uORB ↔ FastDDS. |
| Internal queues + uXRCE-DDS client (WL Option A) | WL future | Mirrors PX4 transport pattern. |
| micro-ROS rclc + rmw_microxrcedds (WL Option B) | WL future | Adds rcl/rclc dependency chain. |
| HilBridge / custom RPMsg endpoint (WL current) | WL today | Ring buffer + `AiCommandPacket` over a custom RPMsg endpoint. No DDS. |

See [cr8_runtime_options.md](cr8_runtime_options.md) for the WL Option A vs B
trade-off.

---

## 3. HIL / HITL flow

```
 Host PC                         RZ/V2H board
 ┌──────────────┐                ┌─────────────────────────────────┐
 │ sensor       │ UDP/ROS2 → CA55│ CA55: ROS2 + transport bridge   │
 │ simulator    │ ──────────────►│  (PX4: CustomXRCEAgent;         │
 └──────────────┘                │   WL current: HilBridge/custom; │
                                 │   WL future: uXRCE / micro-ROS) │
                                 │         │                       │
                                 │         ▼ OpenAMP/RPMsg         │
                                 │ (current WL: HilBridge/custom   │
                                 │  endpoint; future: uXRCE-DDS    │
                                 │  ch1 or micro-ROS)              │
 ┌──────────────┐                │ CR8 FreeRTOS                    │
 │ analyzer     │◄── UART/Eth ───│  simulated_sensor_provider ──►  │
 │ (scope/PC)   │  host_tap (RO) │  app logic ──► actuator backend │
 └──────────────┘                │  (CANFD/PWM disabled or tapped) │
                                 └─────────────────────────────────┘
```

Notes:

- **No channel number is asserted for current WL HIL flow.** Today WL uses the
  HilBridge / custom RPMsg endpoint; a future WL switch to uXRCE-DDS would land
  on ch1.
- For PX4 HIL, the transport stays on ch1 (PX4 bundled uXRCE-DDS), and the
  swap is at the *sensor provider* level inside PX4 modules (PX4 HIL mode).
- `host_analyzer_tap` reads commands from a CR8 mirror buffer; the realtime
  control loop never blocks on the tap.

---

## 4. Real-Hardware Run flow

```
 RZ/V2H board
 ┌─────────────────────────────────────────────────────────────────┐
 │ CA55: ROS2 ─► transport bridge / platform agent                 │
 │   (PX4: CustomXRCEAgent + FastDDS 3.6.1;                        │
 │    WL current: HilBridge/custom RPMsg endpoint;                 │
 │    WL future: uXRCE-DDS agent or micro-ROS agent)               │
 │                       │ OpenAMP/RPMsg transport                 │
 │                       ▼                                         │
 │ CR8 FreeRTOS                                                    │
 │   transport_adapter ─► app logic                                │
 │            │              │                                     │
 │            ▼              ▼                                     │
 │   real_fsp_sensor_   canfd_motor_backend ─► CANFD ─► motors     │
 │   provider           pwm_motor_backend  ─► PWM   ─► ESCs        │
 │                              motor watchdog (CR8, always on)    │
 └─────────────────────────────────────────────────────────────────┘
```

Notes:

- `real_fsp_sensor_provider` uses Renesas FSP drivers for IMU (SPI), wheel
  encoders, ADC channels, and CANFD feedback from smart motor drivers.
- The motor watchdog is a dedicated FreeRTOS task on CR8 — it does not depend
  on CA55 or on the transport. See [safety.md §5](safety.md).
- No host PC is required to run; the analyzer tap is optional and remains
  out-of-loop when connected.

---

## 5. PX4 reference flow (drone, upstream-unchanged)

```
 CR8 (PX4)   uORB modules ─► bundled uxrce_dds_client ─┐
                                                       │ OpenAMP/RPMsg ch1
 CA55  CustomXRCEAgent ◄─── /dev/rpmsg1 ◄──────────────┘
        └─► FastDDS 3.6.1 ─► ROS2 Jazzy /fmu/* topics
```

PX4 keeps its native uORB modules and its own bundled uXRCE-DDS client. The
sensor_provider / actuator_backend role names above are the **WL/custom
firmware** vocabulary; PX4's own equivalents are uORB-publishing driver modules
inside the PX4 tree, and they are **not** re-labeled here.

**Do not wrap PX4 with micro-ROS rclc.** PX4 already serializes uORB → DDS-XRCE
via its bundled client; adding rclc duplicates that path and conflicts with
PX4's failsafe model. See [cr8_runtime_options.md](cr8_runtime_options.md).

---

## 6. Safety rules (applies to both HIL and real-hardware)

- **Motor watchdog stays on CR8.** It runs as a dedicated FreeRTOS task and
  must not depend on CA55 or on any transport_adapter being healthy.
- **Host analyzer / tap is out-of-loop.** Read-only mirror over UART/Ethernet.
  The realtime control loop must close inside CR8 with the tap disconnected.
- **HIL sensor simulator must match the real provider's logical contract.**
  Same units, frame conventions, sample rate, and message schema. A mismatch
  here turns HIL into a useless or actively misleading test.
- **No dynamic allocation in the hard-realtime path.** Stated as a rule for
  any future implementation of these roles; not enforced by this docs round.

---

## 7. Out of scope this round

- Concrete C++ headers for the roles above (`ISensorProvider`, etc.).
- WL migration code from HilBridge/queue to uXRCE-DDS or micro-ROS.
- SITL (Software-in-the-Loop) — intentionally deferred.
- New RPMsg channels or any ABI change.
