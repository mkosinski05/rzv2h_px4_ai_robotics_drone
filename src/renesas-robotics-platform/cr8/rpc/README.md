# cr8/rpc — generic CR8 RPC client (CR8 → CA55 over RPMsg channel 0)

Platform-owned generic client for the cross-core RPC protocol (file/dir/clock/reboot/session
ops delegated to the CA55 agent — CR8 has no MMC/FS/network). Moved out of the drone repo in
RPC consolidation PR-C (after the PR-A FS/logger split and the PR-B transport-hook injection).

## What this package owns (and what it does NOT)

| Owned here (`cr8/rpc/`) | Product-local (NOT here) |
|---|---|
| `openamp_rpc_client.c/.h` — request/response engine: pending-slot table, request-id allocation, poll-driven timed wait, RX dispatch (`px4_openamp_rpc_handle_message`), session reset | transport binding TU implementing `openamp_rpc_transport.h` (drone: `src/runtime/openamp_rpc_transport_binding.c` — binds `rpmsg_ept`, the global transport lock, the remoteproc poll walk) |
| `rpc_fs_client.c` — generic FS/dir/clock/reboot/session RPC wrappers (`rzv_remote_fs_*`) + the async helpers (`remote_storage_rpc_async.h`) | logger fast-path TU implementing `rpc_logger_stream.h` (drone: `src/rpc/rpc_logger_stream.c` — PX4 `.ulg` latch/SHM-ring/acked-ctrl policy) |
| `openamp_rpc_transport.h` — transport hook seam: `cr8_rpc_transport_{ept,lock,unlock,ready,poll}` | the rpmsg endpoint itself + OpenAMP bring-up (product runtime) |
| `rpc_logger_stream.h` — logger fast-path hook seam consumed by `rpc_fs_client.c` | CA55-side RPC server (`ca55/agent/.../px4_openamp_rpc_server.cpp`, drone plugin) |
| `openamp_rpc.h` — thin shim over the canonical wire ABI `shared/rpc/openamp_rpc_wire.h` | |

Both hook seams are **REQUIRED symbols — no weak defaults**: a product that compiles these TUs
without its binding/logger TUs fails at link (fail-closed on the flight boot path). A product
without a logger stream provides stubs whose `logger_stream_ready()` returns false — every
fast-path call site in `rpc_fs_client.c` then falls back to plain RPC.

## Consumption (drone pattern)

Compile `cr8/rpc/openamp_rpc_client.c` + `cr8/rpc/rpc_fs_client.c` into the firmware target and
put `cr8/rpc` on the include path. Provide the two product TUs above. The wire ABI is gated by
`tools/check-rpc-wire-abi.py`; the transport seam is gated by the PR-B nm rule — the generic
client objects must have ZERO references to `rpmsg_ept` / `px4_openamp_transport_lock/unlock` /
`is_rpmsg_ept_ready` (undefined surface = the 5 transport hooks + the `rpc_logger_stream.h`
seam symbols only).

## Naming note

The public API keeps the historical `px4_openamp_rpc_*` / `rzv_remote_fs_*` prefixes (used by
PX4 modules and board shims); renaming is deliberately out of scope for the move PRs.
