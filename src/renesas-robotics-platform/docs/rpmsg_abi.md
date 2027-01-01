# RPMsg ABI Contract — rzv2h-platform

> **Rule:** Three locations hard-code the addresses below and MUST always agree:
> `bridge/openamp/OpenAMP_RPMsg_cfg.h`, `bridge/openamp/rsc_table.c`, Linux DTB (CA55 side).
> Any memory map change must bump `RSC_TABLE_VERSION` and `RPMSG_ABI_VERSION`.

---

## 1. Shared Memory Layout

| Region | Base Address | Size | Notes |
|--------|-------------|------|-------|
| Full IPC SDRAM | `0x43000000` | 8 MB | CA55 allocates; CR8 accesses via MPU region 6 |
| **vdev 0** (RPC + XRCE-DDS) | `0x43000000` | — | |
| vdev0 Vring0 TX (CR8→CA55) | `0x43000000` | 1 MB | CR8 writes |
| vdev0 Vring1 RX (CA55→CR8) | `0x43050000` | 1 MB | CA55 writes |
| vdev0 SHM pool | `0x43200000` | 3 MB | Shared payload buffers |
| **vdev 1** (Logger) | `0x43100000` | — | |
| vdev1 Vring0 TX (CR8→CA55) | `0x43100000` | 1 MB | CR8 writes |
| vdev1 Vring1 RX (CA55→CR8) | `0x43150000` | 1 MB | Rarely used |
| vdev1 SHM pool | `0x43500000` | 3 MB | Logger payload |

**CR8 MPU Region 6:** base `0x43000000`, size 8 MB, must be `Normal Non-cacheable + Shareable`.
Address change → also update `src/runtime/mpu_region_table.c`.

---

## 2. Channel Assignment

| Channel | CA55 device | CR8 service name | Direction | Content |
|---------|------------|-----------------|-----------|---------|
| 0 — RPC | `/dev/rpmsg0` | `rpmsg-service-0` | Bidirectional | File / socket / clock / reboot RPC |
| 1 — XRCE-DDS | `/dev/rpmsg1` | `rpmsg-service-1` | Bidirectional | PX4 uORB ↔ ROS2 (FastDDS CDR) |
| 2 — Logger | `/dev/rpmsg2` | `rpmsg-logger-0` | CR8→CA55 | Fast-path log ring buffer |

**Critical:** `XRCE_COMM_CORE` in `/etc/default/custom_xrce_agent` MUST be even.
Value = channel index × 2 (channel 1 → `XRCE_COMM_CORE=2`). Odd value → bridge never connects.

---

## 3. Version Fields

### `RSC_TABLE_VERSION`

Defined in `bridge/openamp/rsc_table.c`:

```c
#define RSC_TABLE_VERSION  0x0002   // bump on any memory layout change
```

Bump when: address, size, vdev count, or service name changes.
Do NOT bump for CA55/CR8 logic changes that leave the layout unchanged.

### `RPMSG_ABI_VERSION`

Defined in `bridge/openamp/OpenAMP_RPMsg_cfg.h`:

```c
#define RPMSG_ABI_VERSION  0x0001   // bump on wire protocol format change
```

Bump when: message framing, header format, or buffer count (`CFG_RPMSG_NUM_BUFS`) changes.

### Runtime Handshake

CA55 side (CustomXRCEAgent) must perform a version check after RPMsg init:

```
1. CA55 calls platform_get_virtio_status() after CR8 signals DRIVER_OK
2. CA55 reads RSC_TABLE_VERSION from the resource table
3. Version mismatch → log a clear FATAL error + REFUSE to start the agent
4. Never silently proceed with a mismatched ABI
```

Example log on mismatch:
```
[FATAL] RPMsg ABI mismatch: expected RSC_TABLE_VERSION=0x0002, got 0x0001
[FATAL] Please reflash CR8 firmware. Agent will not start.
```

---

## 4. Buffer Configuration

| Parameter | Value | Defined in |
|-----------|-------|-----------|
| `CFG_RPMSG_NUM_BUFS` | 1024 (both channels) | `OpenAMP_RPMsg_cfg.h` |
| Buffer size | 512 bytes | `OpenAMP_RPMsg_cfg.h` |
| Shared mutex | `g_openamp_transport_lock` | Serializes channel 0 + 1 |

Channel 0 (RPC) and channel 1 (XRCE-DDS) share vdev 0 vrings.
`g_openamp_transport_lock` is mandatory to prevent concurrent access.

---

## 5. Cache Coherency Rules

CR8 MPU region 6 (`0x43000000`, 8 MB) MUST be configured as:
- `Normal Non-cacheable` — not cached
- `Outer Shareable` — visible to CA55

Without this: CA55 reads stale data from CR8's L2 cache, causing non-deterministic corruption.

Verify in `src/runtime/mpu_region_table.c`:
```c
// Region 6 entry must have:
.shareable = ARM_MPU_ACCESS_OUTER_SHAREABLE,
.cacheable = 0,   // non-cacheable
```

---

## 6. Boot Sequence and Timing

```
T+0s  : U-Boot loads CR8 firmware from /drone-data/cr8_data/*.bin
T+0s  : remoteproc0 powers up CR8
T+30s : CR8 completes init (hard-coded sleep in main_task_entry.c:168)
T+30s : CR8 initializes RPMsg vrings, signals DRIVER_OK
T+30s : CA55 receives DRIVER_OK; /dev/rpmsg0,1,2 appear
T+30s : CustomXRCEAgent may start
```

**Rule:** Do not test RPMsg within the first 30 s after board boot.
Board smoke tests must include `sleep 32` before checking `/dev/rpmsg*`.

---

## 7. Failure Modes and Detection

| Symptom | Likely cause | How to detect | Fix |
|---------|-------------|---------------|-----|
| No `/dev/rpmsg*` | CR8 not loaded or crashed | `dmesg \| grep remoteproc` | Check U-Boot log |
| `DRIVER_OK timeout` | CR8 stuck in 30 s delay | `dmesg \| grep rpmsg` after 35 s | Wait 35 s; if still failing → JLink RTT |
| No `/fmu/*` topics | `XRCE_COMM_CORE` is odd | `cat /etc/default/custom_xrce_agent` | Set to even value + restart |
| RPMsg loopback fails | CR8 RTOS not running | JLink RTT trace | Debug CR8 firmware |
| Agent exits immediately | FastDDS SONAME mismatch | `ldd custom_xrce_agent` | `./compile_agent.sh copy-deps` |

---

## 8. Verification Commands

```bash
# Check RPMsg channels are up:
ssh root@<board> "ls /dev/rpmsg*"
# Expected: /dev/rpmsg0  /dev/rpmsg1  /dev/rpmsg2

# Check remoteproc logs:
ssh root@<board> "dmesg | grep -E '(remoteproc|rpmsg)'"
# Expected: "rpmsg0: new channel: 0x400 -> 0x1"

# Check XRCE_COMM_CORE:
ssh root@<board> "grep XRCE_COMM_CORE /etc/default/custom_xrce_agent"
# Expected: XRCE_COMM_CORE=0  (or 2, 4 — any even value)

# RPMsg loopback test (channel 0):
ssh root@<board> "sudo rpmsg_sample_client"
# Select [4] CR8_0 → type "hello" → CR8 echoes back → "e" to exit
```
