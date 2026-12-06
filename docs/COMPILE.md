# Compile Troubleshooting

Fixes for the problems hit when building this repo from a clean tree on an Ubuntu dev machine with `./compile.sh clean` followed by `./compile.sh build`. They are listed in the order they appear. Each one blocks the build until it is resolved.

The build has two halves:

| Half | What it builds | Where the output lands |
|------|----------------|------------------------|
| CR8 (Cortex-R8) | PX4 on FreeRTOS, via CMake superbuild + Ninja | `Debug/` |
| CA55 (Cortex-A55) | `CustomXRCEAgent` + runtime library closure, via the platform submodule | `board/ca55/agent/` |

The CR8 half built without changes. All of the problems below are in the CA55 agent step.

## 1. Environment variables

```bash
export TOOLCHAIN_BASE_PATH="/opt/toolchains/"
export POKY_ENVIRONMENT_SETUP="/opt/poky/3.1.31/environment-setup-aarch64-poky-linux"
unset RZV2H_AGENT_TOOLCHAIN_MODE        # see fix 2
```

- `TOOLCHAIN_BASE_PATH` is read by `cross.cmake`. The CR8 compiler is resolved to `$TOOLCHAIN_BASE_PATH/arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi`. `CLAUDE.md` shows the older form `/opt/toolchains/gcc_arm/13_3-Rel1`. Either works if the directory exists.
- `POKY_ENVIRONMENT_SETUP` only sets the default in `compile.sh` (around line 326). It does **not** control which Poky SDK the CA55 agent uses. See fix 3.

## 2. `toolchain mode=docker but CC/CXX/SDKTARGETSYSROOT not all set`

**Symptom**

```
[WARN] CA55 agent SuperBuild toolchain mismatch (... expected Docker mode); forcing a clean SuperBuild
[agent-core] ERROR: toolchain mode=docker but CC/CXX/SDKTARGETSYSROOT not all set
```

**Cause.** `RZV2H_AGENT_TOOLCHAIN_MODE=docker` was exported in the shell. Docker mode needs `CC`, `CXX` and `SDKTARGETSYSROOT` to be set, which only `board/ca55/agent/run_agent_docker_build.sh` does. This also made `compile.sh` think the cached Poky SuperBuild was stale, so it forced a full clean rebuild of it.

**Fix.** Use Poky mode:

```bash
unset RZV2H_AGENT_TOOLCHAIN_MODE        # or: export RZV2H_AGENT_TOOLCHAIN_MODE=poky
```

If you really want a Docker build, run `board/ca55/agent/run_agent_docker_build.sh` instead of `compile.sh build`.

## 3. `Poky env not found: /opt/toolchains/poky/3.1.31/...`

**Symptom**

```
[agent-core] ERROR: Poky env not found: /opt/toolchains/poky/3.1.31/environment-setup-aarch64-poky-linux
```

**Cause.** The Poky path is hard-coded in the platform submodule, in `src/renesas-robotics-platform/products/drone.yaml`:

```yaml
toolchain: /opt/toolchains/poky/3.1.31/environment-setup-aarch64-poky-linux
```

`tools/build.sh` exports that value as `POKY_ENV`, and `build_agent_core.sh` requires the file to exist. Exporting `POKY_ENVIRONMENT_SETUP` does not change it. On this machine the SDK is installed at `/opt/poky/3.1.31/`, and `/opt/toolchains/poky/` only held `5.0.6`.

**Fix.** Add a symlink so the manifest path resolves. This leaves the repo, which pins the submodule by SHA, unchanged:

```bash
sudo ln -s /opt/poky/3.1.31 /opt/toolchains/poky/3.1.31
ls /opt/toolchains/poky/3.1.31/environment-setup-aarch64-poky-linux   # must exist
```

Run the `ln` once. Running it again creates a nested link inside the real SDK directory. Poky SDKs embed absolute paths, so don't move or copy the SDK instead of linking it.

## 4. `platform checkout is dirty`

**Symptom**

```
[agent-core] platform HEAD matches product pin: ab3fbee...
[agent-core] ERROR: platform checkout is dirty — release builds require a clean tree; set ALLOW_DIRTY=1 for local dev
```

**Cause.** `src/renesas-robotics-platform` is at the pinned commit but has uncommitted changes (for example under `ca55/agent/ai/`). `build_agent_core.sh` refuses to build a dirty platform unless told otherwise.

**Fix for local development**

```bash
ALLOW_DIRTY=1 ./compile.sh build
```

The agent built this way contains code that is not at the pinned SHA, so it is not a reproducible release build. For a release, commit or stash the platform changes and update the pin first.

## 5. `PermissionError: ... 'board/ca55/deploy_ca55.sh'`

**Symptom**

```
PermissionError: [Errno 13] Permission denied: 'board/ca55/deploy_ca55.sh'
```

(raised from `src/renesas-robotics-platform/tools/deploy_board.py` while staging the library closure)

**Cause.** The execute bits were lost on files in this working tree, for example when it was copied or checked out on a filesystem that drops them. Git still tracks the files as `100755`, and `git diff --summary` shows `mode change 100755 => 100644` for them. This is also why `git status` showed so many modified files.

**Fix.** Restore the modes git expects. Run it from the repo root:

```bash
git diff --summary | awk '/mode change 100755 => 100644/ {print $NF}' | xargs -r chmod +x
```

`git diff --summary` only covers the top-level repo. If another "Permission denied" appears under `src/renesas-robotics-platform`, run the same command from inside that directory.

Setting `git config core.fileMode false` hides the mode changes but does not make the scripts executable.

## Putting it together

```bash
export TOOLCHAIN_BASE_PATH="/opt/toolchains/"
export POKY_ENVIRONMENT_SETUP="/opt/poky/3.1.31/environment-setup-aarch64-poky-linux"
unset RZV2H_AGENT_TOOLCHAIN_MODE

./compile.sh clean
ALLOW_DIRTY=1 ./compile.sh build
```

One-time setup: the symlink in fix 3 and the `chmod` in fix 5.

## Expected output

CR8 firmware (RelWithDebInfo):

- `Debug/rzv2h_px4_freertos_itcm.bin` and `Debug/rzv2h_px4_freertos_sdram.bin` (about 1.88 MB)
- `Debug/rzv2h_px4_freertos.elf` and `.map`
- `Debug/BUILD_TYPE_STAMP`, which should report `gate=pass`

CA55 agent:

- `board/ca55/agent/build_platform/CustomXRCEAgent` (about 22 MB)
- `board/ca55/agent/agent_closure/`, the Fast-CDR, Fast-DDS, Micro XRCE agent, `libssl` and `libcrypto` libraries (about 367 MB)
- `board/ca55/agent/agent_closure.SHA256SUMS`

Not produced by `compile.sh build`:

- The ROS 2 workspace. Build it with `./tools/build_app.sh ros-board`.
- Anything on the board. Deploy with `./compile.sh deploy-cr8` and `RZV_TARGET_HOST=<ip> ./tools/build_app.sh deploy`.

## Note on build types

The default build type is `RelWithDebInfo`. `CLAUDE.md` says field flights use the Debug-family artifact until the owner flight gate passes for RelWithDebInfo. Check that before any flight. Never attach propellers during bench, vision or flight-control development.
