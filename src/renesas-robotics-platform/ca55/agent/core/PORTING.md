# ca55/agent/core — Porting notes

## Where the files in this directory compile (target map)

The platform `ca55/agent/CMakeLists.txt` (+ the product preset, e.g.
`cmake/preset-drone.cmake`) owns this — products no longer hand-author the list. But the
**target each file belongs to is a contract** (the nm split-gate and the product-flag-leak
guard enforce it). Since the #4 core/plugin split, the files in `ca55/agent/core/` do
**not** all compile into the core lib:

| Target | Files (from this directory) | Product macros? |
|--------|------------------------------|-----------------|
| `CustomXRCEAgent_core` (static lib, **product-neutral**) | `helper.c`, `rz_rproc.c`, `platform_info.c`, `rz_init.c`, `agent_plugin_noop.c` (weak hook fallbacks incl. RPC no-ops) | **No** — must compile identically for any product |
| `CustomXRCEAgent` (executable) | `custom_agent.cpp` (has `main()`, calls the `agent_plugin_*` hooks) | **No** — stays neutral; the plugin carries product code |
| `agent_plugin_drone` (drone plugin) | `px4_openamp_rpc_server.cpp`, `param_converter.cpp` | **Yes** — `-DENABLE_AI_CAMERA`, etc. |

`px4_openamp_rpc_server.cpp` + `param_converter.cpp` physically live under `core/` for
historical reasons but are **drone-plugin TUs** (#4): they are reached from `custom_agent.cpp`
via the strong `agent_plugin_rpc_*` hooks, which override the weak no-ops in
`agent_plugin_noop.c`. WL compiles neither (its plugin implements no PX4 RPC server, so the
weak no-ops stay). Do **not** add them to `CustomXRCEAgent_core` — the product-flag-leak
guard (classifies by CMake target) and the nm split-gate will fail the build if you do.

### Files intentionally excluded

| File | Why |
|------|-----|
| `global_vars.c` | Defines `init_global_vars()` — same symbol is defined inside `custom_agent.cpp` as `extern "C"`. Linking both causes an ODR violation and a link error. This file exists for standalone diagnostic tools only. |
| `cr8_log_reader.c` | Opens `/dev/rpmsg2` (the logger endpoint). `custom_agent.cpp` also opens this device. Running both simultaneously causes an RPMsg endpoint conflict. Build this file as a separate standalone binary (`cr8_log_reader`) — never as part of CustomXRCEAgent. |

**Do NOT use a glob (`*.c *.cpp`) to collect sources from this directory.**
The explicit list above is the contract.

## Per-project overrides

### MAX_READ_WAIT (rz_rproc.c)

Busy-poll iteration limit for MHU register write confirmation.
Default: 60,000 (drone).
Override per-project via compiler flag:

```cmake
target_compile_definitions(CustomXRCEAgent PRIVATE MAX_READ_WAIT=10000000)
```

### CONFIG_RPMSG_LOGGER (custom_agent.cpp)

Set this to enable the logger RPMsg channel (`/dev/rpmsg2`, `rpmsg-logger-0`).
Drone always enables it:

```cmake
target_compile_definitions(CustomXRCEAgent PRIVATE CONFIG_RPMSG_LOGGER=1)
```

WL omits this definition to disable the logger channel.
