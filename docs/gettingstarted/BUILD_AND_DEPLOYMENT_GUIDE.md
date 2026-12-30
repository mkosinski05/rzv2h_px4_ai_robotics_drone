# RZ/V2H Drone — Complete Build, DRP-AI Model & Deployment Guide

End-to-end reference for building the **Cortex-R8 (CR8)** PX4/FreeRTOS firmware, building the **Cortex-A55 (CA55)** XRCE-DDS agent and **ROS 2 Jazzy** stack, compiling **DRP-AI** models, preparing the **microSD card**, configuring **U-Boot / DTB / systemd**, and deploying everything to the **Renesas RZ/V2H RDK**.

> [!CAUTION]
> **Safety:** Never attach propellers during bench, vision, or flight-control development. Keep an RC kill switch handy before any live test. Field flights should use the `Debug`-family CR8 artifact until the owner flight gate passes for `RelWithDebInfo` (see [CLAUDE.md](../../CLAUDE.md)).

---

## Table of Contents

1. [System Architecture Overview](#1-system-architecture-overview)
2. [Official RZ/V2H RDK Documentation & Links](#2-official-rzv2h-rdk-documentation--links)
3. [Host Prerequisites & Environment Setup](#3-host-prerequisites--environment-setup)
4. [Building the CR8 Core (PX4 on FreeRTOS)](#4-building-the-cr8-core-px4-on-freertos)
5. [Building the CA55 Core (XRCE Agent & ROS 2 Jazzy)](#5-building-the-ca55-core-xrce-agent--ros-2-jazzy)
6. [Building DRP-AI Models](#6-building-drp-ai-models)
7. [SD Card Partitions & Runtime Config](#7-sd-card-partitions--runtime-config)
8. [U-Boot Setup, DTB & GPU Overlay](#8-u-boot-setup-dtb--gpu-overlay)
9. [Deploying CR8 Firmware](#9-deploying-cr8-firmware)
10. [Deploying CA55 Agent & ROS 2 Applications](#10-deploying-ca55-agent--ros-2-applications)
11. [Linux systemd Services & Networking](#11-linux-systemd-services--networking)
12. [Video Streaming (GStreamer → QGroundControl)](#12-video-streaming-gstreamer--qgroundcontrol)
13. [End-to-End Verification Checklist](#13-end-to-end-verification-checklist)
14. [Common Build & Boot Troubleshooting](#14-common-build--boot-troubleshooting)
15. [Related Repository Documentation](#15-related-repository-documentation)

---

## 1. System Architecture Overview

```text
┌────────────────────────────────────────────────────────────────────────┐
│                            RZ/V2H SoC                                  │
│                                                                        │
│  ┌──────────────────────────┐  OpenAMP/RPMsg  ┌──────────────────────┐ │
│  │  Cortex-R8 (CR8)         │◄───────────────►│  Cortex-A55 (CA55)   │ │
│  │  PX4 v1.16 + FreeRTOS    │                 │  Linux + ROS 2 Jazzy │ │
│  │                          │                 │                      │ │
│  │  • Sensors (SPI/I2C/UART)│                 │  • CustomXRCEAgent   │ │
│  │  • EKF2 / Controllers    │                 │    (V4L2 + DRP-AI +  │ │
│  │  • PWM/ESC outputs       │                 │     GStreamer H.264) │ │
│  │  • uXRCE-DDS Client      │                 │  • ActiveTrack /     │ │
│  │  • 0xDEADBEEF handshake  │                 │    Gesture / Follower│ │
│  └──────────────────────────┘                 └──────────────────────┘ │
└────────────────────────────────────────────────────────────────────────┘
```

| Core / Subsystem | Software Stack | Build Output | Target Location on Board |
|---|---|---|---|
| **CR8** | PX4 v1.16 (`libpx4.a`) + FreeRTOS + FSP HAL | `Debug/rzv2h_px4_freertos_itcm.bin`, `_sdram.bin`, `.elf`, `.map` | `/boot/cr8_data/` (SD p2) |
| **CA55 Agent** | `CustomXRCEAgent` + FastDDS 3.6.1 / FastCDR closure | `board/ca55/agent/build_platform/CustomXRCEAgent`, `agent_closure/` | `/usr/bin/CustomXRCEAgent`, `/home/root/agent_libs/` |
| **CA55 ROS 2** | ROS 2 Jazzy packages (`rzv2h_bringup_drone`, perception, gesture, follower) | `board/ca55/ros2_ws/install/` (`aarch64` only) | `/home/root/ros2_ws/install/` |
| **DRP-AI Models** | YOLOv8s-pose, YOLOv8n fallback, optional YOLOX hand & hand landmark | `mera.plan`, `sub_0000__CPU_DRP_TVM/deploy.*`, `preprocess/` | `/home/root/ai_models/<model_name>/` |
| **Runtime Config** | `config.txt`, `extras.txt`, saved BSON `params` | Text / BSON files | `/drone-data/cr8_data/` (SD p3) |

---

## 2. Official RZ/V2H RDK Documentation & Links

Use the official Renesas portals below for base board bring-up before layering this drone stack on top:

| Topic | Official Link | Notes |
|---|---|---|
| **RZ/V2H RDK Online User Manual** (SD card image, boot modes, camera, ROS 2, GStreamer, advanced setup) | https://renesas-rdk.github.io/rzv2h_rdk_documentation/ | Primary Sphinx/Read the Docs manual for the RDK (Getting Started, SD card flashing, DIP switches, device tree overlays, ROS 2 Jazzy stack). |
| **RDK Documentation Repo & Offline PDFs** | https://github.com/renesas-rdk/rzv2h_rdk_documentation | Source repo containing prebuilt PDFs: `docs/pdf/WS125_Robotic_Development_Kit_User_Manual.pdf` and `docs/pdf/WS125-V2HRDKREFZ-Hardware-Manual.pdf`. |
| **Renesas RDK GitHub Organization** | https://github.com/renesas-rdk | Hosts RDK ROS 2 packages, BSP resources, and `rzv_pose_estimation`. |
| **RZ/V2H Product Page** | https://www.renesas.com/en/products/rz-v2h | Hardware manuals, datasheets, and downloads. |
| **RZ/V2H AI SDK (Build / Yocto / Poky SDK)** | https://renesas-rz.github.io/rzv_ai_sdk/5.00/howto_build_aisdk_v2h.html | Building AI SDK source code, SD card image (`.wic.gz`), and `populate_sdk` for the `core-image-weston` Poky SDK. |
| **RZ/V2H AI SDK Download** | https://www.renesas.com/us/en/software-tool/rzv2h-ai-software-development-kit | `RTK0EF0180F06000SJ.zip` (v6.00+ required for `compile_model.sh`). |
| **DRP-AI Translator i8 Download** | https://www.renesas.com/software-tool/drp-ai-translator-i8 | `r20ut5460ej0111-drp-ai-translator-i8.zip` (v1.11+ required for model quantization/compilation). |
| **DRP-AI TVM (RUHMI) Repository** | https://github.com/renesas-rz/rzv_drp-ai_tvm | Model compilation framework, Dockerfiles, and tutorials. |
| **DRP-AI TVM — Compile Sample Model** | https://renesas-rz.github.io/rzv_drp-ai_tvm/compile_sample_model.html | Step-by-step sample model compilation. |
| **DRP-AI TVM — Compile Your Own Model** | https://renesas-rz.github.io/rzv_drp-ai_tvm/compile_your_own_model.html | Converting and compiling custom ONNX models. |
| **DRP-AI Memory Expansion Guide** | https://github.com/renesas-rz/rzv_drp-ai_tvm/blob/main/docs/model_list/how_to_expand_drpai_memory.md | Expanding the default 512 MB DRP-AI area for large models. |
| **Renesas e² studio IDE** | https://www.renesas.com/en/software-tool/e-studio | Required only when regenerating the CR8 BSP/HAL from `configuration.xml`. |
| **ROS 2 Jazzy Documentation** | https://docs.ros.org/en/jazzy/ | ROS 2 Jazzy installation, CLI, DDS, and colcon docs. |
| **Renesas Standalone Hand-Landmark Package** | https://github.com/renesas-rdk/rzv_pose_estimation | Alternative ROS-topic-based YOLOX + HRNetV2/MediaPipe/RTMPose hand-landmark package. |
| **ARM GNU Toolchain (`arm-none-eabi`)** | https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads | Install v13.3.Rel1 for CR8 builds. |
| **PX4 Autopilot Documentation** | https://docs.px4.io/ | `rcS` startup, drivers, uORB, parameters, board porting. |

### Base RDK Setup Tasks Covered by the Official Docs

Follow the [RZ/V2H RDK Online User Manual](https://renesas-rdk.github.io/rzv2h_rdk_documentation/) for:

1. **Creating & flashing the SD card image:** Download the prebuilt RDK/AI SDK image (`.wic.gz` / `.wic.bmap`), flash to a high-speed microSD card (≥ 16 GB, Class 10 / UHS-I recommended) using `bmaptool`, `dd`, or BalenaEtcher, and set board DIP switches for eSD/xSPI boot.
2. **Installing the camera:** Connect a supported MIPI CSI-2 camera (e.g., e-CAM22_CURZH) or USB UVC webcam (`/dev/video0`), configure the required camera device tree overlay if using MIPI, and verify with `v4l2-ctl --list-formats-ext -d /dev/video0`.
3. **Installing/verifying ROS 2 Jazzy:** The RDK Ubuntu 24.04 image uses ROS 2 Jazzy (`/opt/ros/jazzy/setup.bash`). Verify `ros2` packages and DDS environment before deploying this repo's `ros2_ws`.
4. **Installing/verifying GStreamer:** Confirm `gst-launch-1.0` and the Renesas hardware codec plugin (`omxh264enc` / `omxh265enc`) are installed (`gst-inspect-1.0 omxh264enc`). For this drone repo's hardware H.264 pipeline to QGC, see [Section 12](#12-video-streaming-gstreamer--qgroundcontrol).

---

## 3. Host Prerequisites & Environment Setup

### Hardware / OS
- **Host PC:** x86_64 Linux (Ubuntu 20.04+ / 22.04 / 24.04 recommended)
- **Target:** Renesas RZ/V2H RDK booted with a microSD card (≥ 16 GB)
- **Optional:** SEGGER J-Link for CR8 RTT logs and GDB debugging

### System Packages
```bash
sudo apt-get update
sudo apt-get install -y build-essential git cmake ninja-build python3 python3-pip \
  device-tree-compiler unzip curl file
```

`compile.sh` automatically installs required Python packages (`empy==3.3.4`, `pyyaml`, `kconfiglib`, `pyros-genmsg`, `pyros-genpy`, `jinja2`, `jsonschema`, `lxml`), retrying with `--break-system-packages` on PEP 668 systems (Python ≥ 3.11).

### Clone Repository & Submodules
```bash
git clone --recurse-submodules https://github.com/mkosinski05/rzv2h_px4_ai_robotics_drone.git
cd rzv2h_px4_ai_robotics_drone
git submodule update --init --recursive
```

> [!NOTE]
> If execute bits were lost when copying/extracting the working tree, restore them once from the repo root (and inside `src/renesas-robotics-platform/` if needed):
> ```bash
> git diff --summary | awk '/mode change 100755 => 100644/ {print $NF}' | xargs -r chmod +x
> ```

### Install CR8 Toolchain (ARM GNU 13.3.Rel1)
```bash
cd /tmp
wget https://developer.arm.com/-/media/Files/downloads/gnu/13.3.rel1/binrel/arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi.tar.xz
sudo mkdir -p /opt/toolchains/gcc_arm/13_3-Rel1
sudo tar -xf arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi.tar.xz \
  -C /opt/toolchains/gcc_arm/13_3-Rel1 --strip-components=1
/opt/toolchains/gcc_arm/13_3-Rel1/bin/arm-none-eabi-gcc --version
```

### Install CA55 Toolchain (Choose One)

- **Option A — Poky SDK 3.1.31** (default for `compile.sh` / `tools/build_app.sh agent`):
  Install the **`core-image-weston`** SDK (a *minimal* SDK omits OpenAMP/libmetal headers and fails with `metal/sys.h: No such file or directory`). The manifest `src/renesas-robotics-platform/products/drone.yaml` expects:
  ```text
  /opt/toolchains/poky/3.1.31/environment-setup-aarch64-poky-linux
  ```
  If your SDK is installed under `/opt/poky/3.1.31`, create a symlink once (do not copy/move Poky SDKs because they embed absolute paths):
  ```bash
  sudo ln -s /opt/poky/3.1.31 /opt/toolchains/poky/3.1.31
  ```
  To build the SDK from Yocto yourself: follow [How to build RZ/V2H AI SDK Source Code](https://renesas-rz.github.io/rzv_ai_sdk/5.00/howto_build_aisdk_v2h.html) and run `MACHINE=rzv2h-evk-ver1 bitbake core-image-weston -c populate_sdk`.

- **Option B — Docker Cross-Build Image** (no local Poky install needed; required for `ros-board`):
  ```bash
  docker pull ghcr.io/renesas-rdk/rzv2h_ubuntu_xbuild:latest
  ```

### e² studio BSP Generation (One-Time, Only If BSP Is Missing or `configuration.xml` Changes)

The generated FSP/FreeRTOS/OpenAMP files (`rzv/`, `rzv_cfg/`, `rzv_gen/`, `script/`) are generated from [configuration.xml](../../configuration.xml):

1. Install [e² studio](https://www.renesas.com/en/software-tool/e-studio) with the RZ/V2H device support pack.
2. **File → Import → Existing Projects into Workspace** → select this repository root.
3. Open `configuration.xml` and click **Generate Project Content**.

---

## 4. Prepare RZV2H RDK
- Create [RZV2H RDK SD Ubuntu Image](https://renesas-rdk.github.io/rzv2h_rdk_documentation/latest/chapter-1/quick_setup_guide.html)
- Install Camera
- Install [Video Codec Library (Gstreamer)](https://renesas-rdk.github.io/rzv2h_rdk_documentation/latest/chapter-3/codec/codec.html#)
- Install ROS2
```bash
    wget https://raw.githubusercontent.com/renesas-rdk/ros2_demo_workspace/refs/heads/main/common_utils/apt_install_ros2.sh
    chmod +x apt_install_ros2.sh
    sudo ./apt_install_ros2.sh
```
- Optional
  - [Allow Root SSH](../util/AllowRootSSH.md) removes password requirement
  - Install [USB Wi-Fi Adapter Support](https://renesas-rdk.github.io/rzv2h_rdk_documentation/latest/chapter-2/common_interfaces/high_speed_interfaces.html) ( Optional Video Streaming)


## 5. Building the CR8 Core (PX4 on FreeRTOS)

The root [CMakeLists.txt](../../CMakeLists.txt) runs a CMake + Ninja superbuild that cross-compiles PX4 (`px4_external`, board `renesas_rzv_default`, `PX4_BUILD_LIB_ONLY=ON`) as `libpx4.a` and links it with the FreeRTOS/FSP/OpenAMP BSP.

### Environment Variables
```bash
export TOOLCHAIN_BASE_PATH="/opt/toolchains/gcc_arm/13_3-Rel1"
# (Or "/opt/toolchains/" if arm-gnu-toolchain-13.3.rel1-x86_64-arm-none-eabi lives directly inside it)
export POKY_ENVIRONMENT_SETUP="/opt/toolchains/poky/3.1.31/environment-setup-aarch64-poky-linux"
unset RZV2H_AGENT_TOOLCHAIN_MODE   # ensure Poky mode if compile.sh also builds the CA55 agent
```

### Apply patches to px4 submodule
```bash
# Apply PX4 patch
git -C px4 apply ../patch/px4.patch
```

### Build Commands
```bash
# CR8 + CA55 agent (default incremental build)
./compile.sh build

# CR8 only (skip CA55 agent, matches CI)
RZV_SKIP_CA55_AGENT=ON ./compile.sh build

# Clean rebuild (recommended after branch switches or major flag/sensor changes)
./compile.sh rebuild

# Full clean
./compile.sh clean

# Build Debug variant (rollback / flight-gate artifact)
CMAKE_BUILD_TYPE=Debug ./compile.sh rebuild
```

For local development when `src/renesas-robotics-platform/` has uncommitted edits, prefix with `ALLOW_DIRTY=1`:
```bash
ALLOW_DIRTY=1 ./compile.sh build
```

### Useful `compile.sh` Options

| Variable | Default | Purpose |
|---|---|---|
| `CMAKE_BUILD_TYPE` | `RelWithDebInfo` | `RelWithDebInfo` or `Debug`. |
| `RZV_SKIP_CA55_AGENT` | `OFF` | Set `ON` to build CR8 only. |
| `RZV_MAVLINK_USE_OPENAMP` | `OFF` | Route MAVLink over OpenAMP instead of UART5/SiK. |
| `RZV_FW_GATE_OVERRIDE` | `0` | Bypass the ±5% SDRAM binary size gate (use deliberately). |
| `BUILD_VERBOSE` | `OFF` | Enable verbose compiler output. |
| `NINJA_JOBS` | auto | Limit parallel build jobs. |

### Expected Outputs (always under `Debug/`)
- `Debug/rzv2h_px4_freertos_itcm.bin` — ITCM image (first instructions executed by CR8)
- `Debug/rzv2h_px4_freertos_sdram.bin` — SDRAM image (~1.88 MB for `RelWithDebInfo`, ~2.13 MB for `Debug`)
- `Debug/rzv2h_px4_freertos.elf` and `.map` — symbols for GDB and RTT extraction
- `Debug/BUILD_TYPE_STAMP` — provenance stamp checked by `deploy-cr8` (should show `GATE=pass`)

### Post-Build Checks
`compile.sh` automatically runs:
1. **Firmware size gate (`check_fw_artifact`):** fails if the SDRAM binary diverges > ±5% from the expected reference size for the build type (`Debug`: `2132716` B, `RelWithDebInfo`: `1877028` B).
2. **Memory layout check:**
   ```bash
   python3 tools/memory/check_sections.py Debug/rzv2h_px4_freertos.map
   ```

### Optional: Adding/Changing Built-In PX4 Sensors
Because there is no NuttX `nsh>` shell, built-in driver changes require updating:
1. `px4/boards/renesas/rzv/default.px4board` (`CONFIG_DRIVERS_*=y`)
2. `px4/boards/renesas/rzv/init/rcS` (driver `start` command)
3. `px4/boards/renesas/rzv/init/rc.board_defaults.cmds` (factory `param set` defaults)

Then run `./compile.sh rebuild`. (For runtime sensor/EKF tuning without rebuilding, use `config.txt` in [Section 7](#runtime-config-configtxt--extrastxt).)

---

## 6. Building the CA55 Core (XRCE Agent & ROS 2 Jazzy)

[tools/build_app.sh](../../tools/build_app.sh) wraps the platform build scripts in `src/renesas-robotics-platform/tools/`.

### 6.1 Build `CustomXRCEAgent` (DRP-AI + GStreamer + Micro-XRCE-DDS Bridge)

#### Apply patch to renesas-robotics-platform submodule
```
# Apply renesas-robotics-platform patch
git -C src/renesas-robotics-platform apply ../../patch/renesas-robotics-platform.patch
```

#### Option A — Using Poky SDK 3.1.31 (default)
```bash
unset RZV2H_AGENT_TOOLCHAIN_MODE
ln -s "$(pwd)/src/renesas-robotics-platform/tools/drpai/rzv_drp-ai_tvm" ../rzv_drp-ai_tvm
./tools/build_app.sh agent
# Add ALLOW_DIRTY=1 if src/renesas-robotics-platform has local edits
ALLOW_DIRTY=1 ./tools/build_app.sh agent
# Add CLEAN_XRCE_SUPERBUILD=1 if changing toolchains or moving the repo directory
```

#### Option B — Using Official Renesas Docker Image (Recommended for Ubuntu 24.04 DRP-AI Runtime)
```bash
# If rzv_drp-ai_tvm lives under src/renesas-robotics-platform/tools/drpai/, symlink it once at ../rzv_drp-ai_tvm:
ln -s "$(pwd)/src/renesas-robotics-platform/tools/drpai/rzv_drp-ai_tvm" ../rzv_drp-ai_tvm

# If switching from a prior Poky build, wipe build_platform first:
rm -rf board/ca55/agent/build_platform

cd board/ca55/agent
./run_agent_docker_build.sh --clean   # pulls/uses ghcr.io/renesas-rdk/rzv2h_ubuntu_xbuild:latest
# Add --allow-dirty if src/renesas-robotics-platform has local edits (env ALLOW_DIRTY=1 is ignored by this script)
# Other options: --pull (refresh image), --no-deps (skip chroot apt install)
```

> [!NOTE]
> The Docker script mounts `${PRODUCT_ROOT}/../rzv_drp-ai_tvm` into the container so the drone preset can link against the DRP-AI runtime libraries.

#### Expected Outputs
- `board/ca55/agent/build_platform/CustomXRCEAgent` (~22 MB, `ELF 64-bit LSB ... ARM aarch64`)
- `board/ca55/agent/agent_closure/` (FastCDR, FastDDS 3.6.1, Micro-XRCE-DDS Agent, `libssl.so.1.1`, `libcrypto.so.1.1`)
- `board/ca55/agent/agent_closure.SHA256SUMS` (build-time closure stamp verified before deploy)

### 6.2 Build the ROS 2 Jazzy Workspace (for the Board)

> [!WARNING]
> Always use `ros-board` for board deployment. Plain `./tools/build_app.sh ros` builds **native `amd64`** binaries into `board/ca55/ros2_ws_native/` for CI/dry-runs only and **must never be deployed to the board**.

```bash
./tools/build_app.sh ros-board
```

What `ros-board` does:
- Runs `src/renesas-robotics-platform/tools/cross_build_ros.sh` inside `ghcr.io/renesas-rdk/rzv2h_ubuntu_xbuild:latest`.
- Automatically extracts the board-compatible prebuilt `aarch64` `px4_msgs` tarball (`external/px4_msgs_prebuilt/px4_msgs_aarch64.tar.gz`) into `board/ca55/.px4_msgs_prebuilt/` to avoid FastCDR ABI incompatibilities caused by building `px4_msgs` from source against the xbuild sysroot.
  - Override with `RZV_PX4_PREBUILT=/path/to/dir-containing-px4_msgs` if needed.
- Writes a merge-install tree to `board/ca55/ros2_ws/install/` and runs an architecture gate confirming `.so` artifacts are `aarch64`.

---

## 7. Building DRP-AI Models

The XRCE agent (`CustomXRCEAgent`) runs DRP-AI inference inside its camera thread (`ai_thread.cpp`).

| Role | Env Variable in `/etc/default/custom_xrce_agent` | Default Board Path | Notes |
|---|---|---|---|
| **Primary (pose + person)** | `AI_MODEL` | `/home/root/ai_models/yolov8s_pose_wo_post` | 17 COCO keypoints (`wo_post`; decoded in C++). ~34 ms Run / ~42 ms Total on-board. |
| **Fallback (detection only)** | `AI_MODEL_FALLBACK` | `/home/root/ai_models/yolov8n` | Object detection only; no pose keypoints for body-pose gestures. |
| **Optional hand-box detector** | `HAND_MODEL_YOLOX` | `/home/root/ai_models/yolox_hand` | 3 outputs `[1,6,H,W]` at 80×80, 40×40, 20×20. |
| **Optional 21-point hand landmark** | `HAND_MODEL` | `/home/root/ai_models/hand_landmark_drpai` | Accepts `[1,21,3]` or `[1,21,64,64]` heatmap output. |

### 7.1  Prerequisites for Model Compilation

1. **Docker Engine** running on the x86_64 host.
2. **Renesas DRP-AI TVM (`rzv_drp-ai_tvm`)** — either as a sibling directory `../rzv_drp-ai_tvm` or cloned inside `src/renesas-robotics-platform/tools/drpai/rzv_drp-ai_tvm` (the script clones it automatically if missing).
3. Download these two archives from Renesas (free account required) and place them in `src/renesas-robotics-platform/tools/drpai/`:
   - **RZ/V2H AI SDK v6.00+:** `RTK0EF0180F06000SJ.zip` ([download](https://www.renesas.com/us/en/software-tool/rzv2h-ai-software-development-kit))
   - **DRP-AI Translator i8 v1.11+:** `r20ut5460ej0111-drp-ai-translator-i8.zip` or its extracted `DRP-AI_Translator_i8-*-Linux-x86_64-Install` ([download](https://www.renesas.com/software-tool/drp-ai-translator-i8))

### 7.2 Build YOLOv8n Detection Model (`compile_model.sh`)

```bash
cd src/renesas-robotics-platform/tools/drpai

# 1. (If starting from PyTorch .pt) Export ONNX (opset 12, 640x640)
python3 -c "from ultralytics import YOLO; YOLO('yolov8n.pt').export(format='onnx', imgsz=640, opset=12, simplify=True)"

# 2. Cut post-processing head so DRP-AI compiles raw Conv outputs
python3 cut_onnx_model.py        # produces yolov8n_cut.onnx

# 3. Compile inside Docker (first image build takes ~20-40 min)
./compile_model.sh --mode fp16   # ~20-22 ms, zero accuracy loss vs FP32 (default)
# OR:
./compile_model.sh --mode int8   # ~16 ms, ~0.5% mAP50 loss (quantized)
```

Output lands in `yolov8n_drpai_fp16/` or `yolov8n_drpai_int8/`.

### 7.3 Convert & Compile YOLOv8-Pose Model (`yolov8s_pose_wo_post`)

Reference guide in repo: [How_to_convert_yolov8pose_onnx_models.md](../../src/renesas-robotics-platform/models/yolov8s_pose_wo_post/v1.0.0/How_to_convert_yolov8pose_onnx_models.md).

1. **Create export venv (inside the DRP-AI TVM container where `$TVM_ROOT` is set):**
   ```bash
   python3 -m venv ${TVM_ROOT}/convert/venvs/ultralytics_yolov8-pose
   source ${TVM_ROOT}/convert/venvs/ultralytics_yolov8-pose/bin/activate
   pip install torch==2.3.1+cpu torchvision==0.18.1+cpu -f https://download.pytorch.org/whl/torch_stable.html
   pip install onnx==1.16.0 onnxruntime==1.20.1 onnxslim==0.1.34 ultralytics==8.3.0
   ```
2. **Export PyTorch model to ONNX (`640x640`, opset 12):**
   ```bash
   yolo mode=export model=yolov8s-pose.pt format=onnx opset=12 imgsz=640
   ```
3. **Cut the redundant post-processing head** (verify node names in Netron if your Ultralytics version differs):
   ```python
   import onnx
   onnx.utils.extract_model(
       "yolov8s-pose.onnx",
       "yolov8s-pose_cut.onnx",
       ["images"],
       [
           "/model.22/cv2.0/cv2.0.2/Conv_output_0",
           "/model.22/cv3.0/cv3.0.2/Conv_output_0",
           "/model.22/cv2.1/cv2.1.2/Conv_output_0",
           "/model.22/cv3.1/cv3.1.2/Conv_output_0",
           "/model.22/cv2.2/cv2.2.2/Conv_output_0",
           "/model.22/cv3.2/cv3.2.2/Conv_output_0",
           "/model.22/cv4.0/cv4.0.2/Conv_output_0",
           "/model.22/cv4.1/cv4.1.2/Conv_output_0",
           "/model.22/cv4.2/cv4.2.2/Conv_output_0",
       ],
   )
   ```
4. **Compile with DRP-AI TVM** following the official [compile_sample_model.html](https://renesas-rz.github.io/rzv_drp-ai_tvm/compile_sample_model.html) or [compile_your_own_model.html](https://renesas-rz.github.io/rzv_drp-ai_tvm/compile_your_own_model.html) tutorial using `compile_onnx_model.py` (`-f float16`) or `compile_onnx_model_quant.py` (INT8).
5. If compiling a large model that exceeds the default 512 MB DRP-AI memory map, expand the region per the [DRP-AI Memory Expansion Guide](https://github.com/renesas-rz/rzv_drp-ai_tvm/blob/main/docs/model_list/how_to_expand_drpai_memory.md).

### 7.4 Mandatory Post-Compile Step: Patch Base Address (`patch_base_addr.py`)

> [!IMPORTANT]
> DRP-AI Translator emits a base address of `0x2400000000` in compiled binaries. On the RZ/V2H board it **must** be patched to `0x00` or inference fails silently.

```bash
python3 src/renesas-robotics-platform/tools/drpai/patch_base_addr.py \
  <model_dir>/sub_0000__CPU_DRP_TVM/deploy.so \
  <model_dir>/deploy.so
```
(The script is idempotent and skips non-matching files safely.)

### 7.5 Expected Model Layout & Deployment to Board

For a MERA2 compiled model directory:
```text
<model_name>/
├── mera.plan
├── model_subgraphs.json
├── sub_0000__CPU_DRP_TVM/
│   ├── deploy.so        # base-address patched
│   ├── deploy.json
│   └── deploy.params
└── preprocess/          # drp_config.mem, drp_param.bin, weight.bin, aimac_*.bin, addr_map.txt
```

Copy to the board:
```bash
scp -r yolov8n_drpai_fp16/ root@<RDK_IP>:/home/root/ai_models/yolov8n/
scp -r yolov8s_pose_wo_post/ root@<RDK_IP>:/home/root/ai_models/yolov8s_pose_wo_post/
```

To validate committed model lockfiles (`model.lock.yaml`):
```bash
python3 src/renesas-robotics-platform/tools/drpai/fetch_model.py validate-lock --offline
```

---

## 8. SD Card Partitions & Runtime Config

### 8.1 Partition Layout

| Partition | Device | Filesystem | Mount | Purpose |
|---|---|---|---|---|
| **p1** | `/dev/mmcblk0p1` | FAT16/FAT32 (~64 MB) | (unmounted) | Renesas boot firmware / bootloader assets — **do not modify**. |
| **p2** | `/dev/mmcblk0p2` | ext4 (~8 GB+) | `/` | Linux rootfs, `/boot/Image`, `/boot/dtb/...`, `/boot/uEnv.txt`, `/boot/cr8_data/*.bin`, `CustomXRCEAgent`, `ros2_ws`, `ai_models`, systemd units. |
| **p3** | `/dev/mmcblk0p3` | ext4 (remaining) | `/drone-data` | Persistent PX4 data: `cr8_data/params`, `cr8_data/etc/config.txt`, `cr8_data/etc/extras.txt`, `cr8_data/log/*.ulg`. |

> [!WARNING]
> Fresh Yocto and Ubuntu RDK SD card images ship with **p1 + p2 only**. Create **p3** *before* adding `/drone-data` to `/etc/fstab`, otherwise boot will wait/fail on the missing partition.

### 8.2 Create Partition 3 (`drone-data`)

**Option A — SD card in a USB reader on your host PC:**
```bash
chmod +x ./prepare_board.sh
sudo ./prepare_board.sh --sdcard /dev/sdX --yes-destroy-sdcard partition
```

**Option B — Directly on the running board over SSH (portable, idempotent):**
```bash
ssh root@<RDK_IP> '
  set -e
  rootpart=$(findmnt -no SOURCE /)
  disk=/dev/$(lsblk -no PKNAME "$rootpart")
  if ! { [ -b "${disk}p3" ] || [ -b "${disk}3" ]; }; then
      echo ",,L" | sfdisk --append "$disk"
      partprobe "$disk"; udevadm settle 2>/dev/null || true; sync
  fi
  for d in "${disk}p3" "${disk}3"; do [ -b "$d" ] && p3="$d"; done
  blkid "$p3" >/dev/null 2>&1 || mkfs.ext4 -F -L drone-data "$p3"
  mkdir -p /drone-data
  grep -q " /drone-data " /etc/fstab || \
    echo "LABEL=drone-data  /drone-data  ext4  defaults,noatime,nofail,commit=5  0 2" >> /etc/fstab
  mount /drone-data
  lsblk -f "$disk"
'
```
Always mount by `LABEL=drone-data` with `nofail` so a missing card never blocks boot.

### 8.3 Runtime Config (`config.txt` / `extras.txt`)

CR8 executes five boot steps in `px4/boards/renesas/rzv/src/shim/px4/px4_startup_shim.cpp`:

| Step | Source | Location | Purpose |
|---|---|---|---|
| 1 | `rc.board_defaults.cmds` | CR8 firmware | Factory-default params |
| 2 | `params` (BSON) | SD p3: `/drone-data/cr8_data/params` | QGC-saved params (override factory) |
| 3 | **`config.txt`** | SD p3: `/drone-data/cr8_data/etc/config.txt` | Sensor driver starts & pinned `param set` overrides (override BSON) |
| 4 | `rcS` | CR8 firmware | Mandatory modules (`sensors`, `ekf2`, `commander`, `mavlink`, controllers) |
| 5 | **`extras.txt`** | SD p3: `/drone-data/cr8_data/etc/extras.txt` | Optional post-boot commands (e.g., `commander calibrate gyro`) |

Create `/drone-data/cr8_data/etc/config.txt` (see [SD_CONFIG.md](SD_CONFIG.md)):
```bash
ssh root@<RDK_IP> "mkdir -p /drone-data/cr8_data/etc"
cat > /tmp/config.txt << 'EOF'
# Example IMU/baro/EKF settings (edit to match hardware)
param set EKF2_MAG_TYPE 5        # 5=NONE (indoor bench), 0=AUTO (outdoor)
param set COM_FORCE_OF_ARM 1
param set COM_OF_NOEST 1
param set COM_OBL_RC_ACT 7
param set COM_FLTMODE6 7
EOF
scp /tmp/config.txt root@<RDK_IP>:/drone-data/cr8_data/etc/config.txt
```

---

## 9. U-Boot Setup, DTB & GPU Overlay

U-Boot loads CR8 firmware and `config.txt`/`extras.txt` into memory, releases CR8 from reset, waits for the `0xDEADBEEF` handshake at `0x41500000`, and then boots Linux.

### 9.1 Memory Address Map

| Address | Size Word | Content |
|---|---|---|
| `0x12040000` | — | CR8 ITCM binary (`boot/cr8_data/rzv2h_px4_freertos_itcm.bin`) |
| `0x41008000` | — | CR8 SDRAM binary (`boot/cr8_data/rzv2h_px4_freertos_sdram.bin`) |
| `0x41500000` | 32-bit flag | CR8-ready handshake (U-Boot zeroes before boot; CR8 writes `0xDEADBEEF`) |
| `0x41710000` | size → `0x41710008` | PX4 BSON `params` (from `mmc 0:3 cr8_data/params`) |
| `0x41720000` | size → `0x41720008` | `config.txt` (from `mmc 0:3 cr8_data/etc/config.txt`) |
| `0x41730000` | size → `0x41730008` | `extras.txt` (from `mmc 0:3 cr8_data/etc/extras.txt`) |
| `0x48080000` | — | Linux kernel `Image` |
| `0x48000000` / `0x57f00000` | — | Flattened Device Tree (`.dtb`) — Ubuntu `uEnv.txt` uses `0x48000000`; Yocto `SETUP.md` uses `0x57f00000` |

### 9.2 Important Kernel `bootargs` Flags

- `clk-ignore-unused`: keeps clocks active for peripherals owned by CR8.
- `panic=1`: auto-reboots 1 s after a cold-boot lockdep panic on Yocto 6.10 (`CONFIG_PROVE_LOCKING=y`).
- `usbcore.autosuspend=-1`: prevents mid-flight USB camera disconnects.
- **Optional CPU2 isolation** (only if `zcat /proc/config.gz` shows `CONFIG_NO_HZ_FULL=y` and `CONFIG_RCU_NOCB_CPU=y` and inference jitter requires it): append `isolcpus=2 nohz_full=2 rcu_nocbs=2`.

### 9.3 Custom CR8 DTB & Mali GPU Overlay (Ubuntu 24.04 Image)

The custom DTB (`r9a09g057h4-rdk-ver1-disabled-spi-gpt-serial-i2c-canfd.dtb`) disables peripherals owned by CR8. On the **Ubuntu 24.04** image, overwriting `rzv2h-rdk-ver1.dtb` directly causes Mali GPU error `-108` because of different GPU `clock-names` and an extra `power-domains` property.

Install the custom DTB under its own name plus the fix overlay (see [DTB_GPU_OVERLAY.md](../DTB_GPU_OVERLAY.md)):
```bash
scp r9a09g057h4-rdk-ver1-disabled-spi-gpt-serial-i2c-canfd.dtb \
  root@<RDK_IP>:/boot/dtb/renesas/rzv2h-rdk-ver1-cr8.dtb
scp board/ca55/dtb/overlays/rzv2h-rdk-1.0-gpu-fix.dtbo \
  root@<RDK_IP>:/boot/dtb/renesas/overlays/
```
(Rebuild the `.dtbo` only if you edit the `.dts`: `dtc -@ -I dts -O dtb -o rzv2h-rdk-1.0-gpu-fix.dtbo rzv2h-rdk-1.0-gpu-fix.dts`.)

### 9.4 Method A (Recommended): `/boot/uEnv.txt`

On stock RDK SPI environments, U-Boot automatically loads and imports `boot/uEnv.txt` from `mmc 0:2` and runs `prodsdboot`. No SPI flash writes are needed.

1. Back up the stock file:
   ```bash
   ssh root@<RDK_IP> "cp /boot/uEnv.txt /boot/uEnv.txt.orig"
   ```
2. Edit `/boot/uEnv.txt` (keep every variable on a **single line** and preserve your stock `apply_ov_audio`, `apply_ov_can`, `apply_ov_spi` lines):
   ```ini
   #enable_overlay_audio_codec=1
   enable_overlay_can=0
   #enable_overlay_spi=1
   mmc_overlays=boot/dtb/renesas/overlays
   mmc_args=setenv bootargs 'rw rootwait earlycon root=/dev/mmcblk0p2 clk-ignore-unused panic=1 usbcore.autosuspend=-1'
   mmc_image=ext4load mmc 0:2 0x48080000 boot/Image
   mmc_fdt=ext4load mmc 0:2 0x48000000 boot/dtb/renesas/rzv2h-rdk-ver1-cr8.dtb
   mmc_codec=ext4load mmc 0:2 0xC7D00000 boot/Codec_Bin.bin
   mmc_opencv=ext4load mmc 0:2 0xC0000000 boot/OpenCV_Bin.bin
   apply_ov_audio=<unchanged stock line>
   apply_ov_can=<unchanged stock line>
   apply_ov_spi=<unchanged stock line>
   apply_ov_gpu=ext4load mmc 0:2 ${dtbo_addr} ${mmc_overlays}/rzv2h-rdk-1.0-gpu-fix.dtbo && fdt apply ${dtbo_addr} && fdt rm /soc/gpu@14850000 power-domains || echo WARN: Failed to apply gpu overlay;
   mmc_ovfdt=if run mmc_fdt; then fdt addr ${dtb_addr}; fdt resize 0x10000; run apply_ov_gpu; run apply_ov_audio; run apply_ov_can; run apply_ov_spi; booti ${image_addr} - ${dtb_addr}; else echo WARN: Cannot load the DT; fi;
   px4_rst=mw.l 0x10420D24 0x04000000; mw.l 0x10420600 0xE000E000; mw.l 0x10420604 0x00030003; mw.l 0x10420908 0x1FFF0000; mw.l 0x10420C44 0x003F0000; mw.l 0x10420C14 0x00000000; mw.l 0x10420908 0x10001000; mw.l 0x10420C48 0x00000020; mw.l 0x10420908 0x1FFF1FFF; mw.l 0x10420C48 0x00000000;
   px4_fw=ext4load mmc 0:2 0x12040000 boot/cr8_data/rzv2h_px4_freertos_itcm.bin; ext4load mmc 0:2 0x41008000 boot/cr8_data/rzv2h_px4_freertos_sdram.bin;
   px4_cfg=mw.l 0x41700000 0x00000000; mw.l 0x41710000 0x00000000; if ext4load mmc 0:3 0x41710008 cr8_data/params; then mw.l 0x41710000 ${filesize}; fi; mw.l 0x41720000 0x00000000; if ext4load mmc 0:3 0x41720008 cr8_data/etc/config.txt; then mw.l 0x41720000 ${filesize}; fi; mw.l 0x41730000 0x00000000; if ext4load mmc 0:3 0x41730008 cr8_data/etc/extras.txt; then mw.l 0x41730000 ${filesize}; fi;
   px4=dcache off; run px4_rst; run px4_fw; run px4_cfg; mw.l 0x10420C14 0x00000003; dcache on;
   cr8wait=dcache off; setenv cr8ok 0; for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do if test ${cr8ok} = 0; then if itest.l *41500000 == deadbeef; then setenv cr8ok 1; echo cr8_ready; else sleep 0.25; fi; fi; done; dcache on; if test ${cr8ok} = 0; then echo cr8_handshake_timeout; md.l 0x41500000 1; fi
   prodsdboot=mw.l 0x41500000 0x00000000; run mmc_args; run mmc_image; run mmc_codec; run mmc_opencv; run px4; run cr8wait; sleep 3; dcache flush; run mmc_ovfdt;
   ```
3. See [UBOOT_UENV_TXT.md](../UBOOT_UENV_TXT.md) for open verification items (codec/OpenCV addresses `0xC7D00000`/`0xC0000000` vs `0xAFD00000`/`0xA8000000`, CAN overlay channels, and p3 existence).

> [!CAUTION]
> **Avoid `fw_setenv` on SPI flash** unless you have verified `/etc/fw_env.config` with read-only checks (`cat /proc/mtd`, `hexdump`, and backup). The RDK SPI flash shares the chip with IPL (BL2/FIP); a wrong offset can brick the board. See [UBOOT_FW_ENV_TOOLS.md](../UBOOT_FW_ENV_TOOLS.md).

### 9.5 Method B (Legacy Yocto SPI Environment): Manual U-Boot Prompt

For Yocto images using `r9a09g057h4-rdk-ver1.dtb`, stop at the U-Boot prompt and run:
```bash
setenv bootargs 'rw rootwait earlycon root=/dev/mmcblk0p2 clk-ignore-unused panic=1 usbcore.autosuspend=-1'
setenv bootdelay 1
setenv bootm_size 0x20000000
setenv kernel_addr_r 0x48080000
setenv fdt_addr_r 0x57f00000
setenv fdt_high 0xffffffffffffffff
setenv initrd_high 0xffffffffffffffff
setenv sd0load 'mmc dev 0; mmc rescan; ext4load mmc 0:2 ${ocaaddr} boot/${ocabin}; ext4load mmc 0:2 ${codaddr} boot/${codbin}; ext4load mmc 0:2 ${kernel_addr_r} boot/Image; ext4load mmc 0:2 ${fdt_addr_r} boot/dtb/renesas/r9a09g057h4-rdk-ver1.dtb; run prodsd0bootargs'
setenv bootcmd_check 'run sd0load'
setenv bootimage 'booti ${kernel_addr_r} - ${fdt_addr_r}'
setenv cr8wait 'dcache off; setenv cr8ok 0; for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do if test ${cr8ok} = 0; then if itest.l *41500000 == deadbeef; then setenv cr8ok 1; echo cr8_ready; else sleep 0.25; fi; fi; done; dcache on; if test ${cr8ok} = 0; then echo cr8_handshake_timeout; md.l 0x41500000 1; fi'
setenv bootcmd 'mw.l 0x41500000 0x00000000; if run bootcmd_check; then echo sd0load_ok; else echo sd0load_retry; sleep 1; if run bootcmd_check; then echo sd0load_ok_retry; else echo sd0load_failed; reset; fi; fi; if run px4; then run cr8wait; sleep 3; dcache flush; run bootimage; else echo px4_load_failed; reset; fi'
setenv px4 'dcache off; mw.l 0x10420D24 0x04000000; mw.l 0x10420600 0xE000E000; mw.l 0x10420604 0x00030003; mw.l 0x10420908 0x1FFF0000; mw.l 0x10420C44 0x003F0000; mw.l 0x10420C14 0x00000000; mw.l 0x10420908 0x10001000; mw.l 0x10420C48 0x00000020; mw.l 0x10420908 0x1FFF1FFF; mw.l 0x10420C48 0x00000000; ext4load mmc 0:2 0x12040000 boot/cr8_data/rzv2h_px4_freertos_itcm.bin; ext4load mmc 0:2 0x41008000 boot/cr8_data/rzv2h_px4_freertos_sdram.bin; mw.l 0x41700000 0x00000000; mw.l 0x41710000 0x00000000; if ext4load mmc 0:3 0x41710008 cr8_data/params; then mw.l 0x41710000 ${filesize}; fi; mw.l 0x41720000 0x00000000; if ext4load mmc 0:3 0x41720008 cr8_data/etc/config.txt; then mw.l 0x41720000 ${filesize}; fi; mw.l 0x41730000 0x00000000; if ext4load mmc 0:3 0x41730008 cr8_data/etc/extras.txt; then mw.l 0x41730000 ${filesize}; fi; mw.l 0x10420C14 0x00000003; dcache on;'
saveenv
reset
```

---

## 10. Deploying CR8 Firmware

`deploy-cr8` and `prepare_board.sh cr8` verify `Debug/BUILD_TYPE_STAMP` (matching build type, SDRAM MD5, and `libpx4.a` manifest MD5) before transferring.

```bash
# Recommended: direct SCP via compile.sh
RZV_TARGET_HOST=<RDK_IP> RZV_TARGET_USER=root ./compile.sh deploy-cr8

# Or via prepare_board.sh (also seeds config.txt/extras.txt stubs if missing)
./prepare_board.sh --host <RDK_IP> cr8

# Offline SD card mode (card in USB reader on host PC)
sudo ./prepare_board.sh --sdcard /dev/sdX cr8

# Field tarball without build env
./prepare_board.sh --pack all          # creates board_deploy.tar.gz
scp board_deploy.tar.gz root@<RDK_IP>:/tmp/
ssh root@<RDK_IP> 'cd /tmp && tar xzf board_deploy.tar.gz && bash board_deploy/install.sh'
```

Reboot the board after deploying CR8 binaries so U-Boot reloads `/boot/cr8_data/rzv2h_px4_freertos_{itcm,sdram}.bin`.

---

## 11. Deploying CA55 Agent & ROS 2 Applications

All live board deploy commands are gated by `ALLOW_BOARD_DEPLOY=true` and do **not** reboot or arm the vehicle.

### 10.1 Deploy `CustomXRCEAgent` & Canonical Libraries
```bash
ALLOW_BOARD_DEPLOY=true RZV_TARGET_HOST=<RDK_IP> ./tools/build_app.sh deploy
```
(Or directly: `ALLOW_BOARD_DEPLOY=true RZV_TARGET_HOST=<RDK_IP> board/ca55/deploy_ca55.sh`.)

What this guarantees:
- Verifies the build-time `agent_closure.SHA256SUMS` stamp.
- Atomically swaps `/home/root/agent_libs` (keeping `/home/root/agent_libs.prev` for rollback) and installs `/usr/bin/CustomXRCEAgent`, `/usr/bin/xrce-agent-start`, and `/etc/systemd/system/custom_xrce_agent.service.d/fastdds-version.conf`.
- Verifies via `/proc/<pid>/maps` that the running agent loads FastDDS **3.6.1** / FastCDR / Micro-XRCE-DDS from `/home/root/agent_libs/` (coexisting safely with system FastDDS **3.5.0** used by ROS 2 Jazzy).

### 10.2 Deploy ROS 2 Workspace (`aarch64` only)
```bash
# Requires ./tools/build_app.sh ros-board first
ALLOW_BOARD_DEPLOY=true RZV_TARGET_HOST=<RDK_IP> ./tools/build_app.sh deploy-ros
```
(Or directly: `ALLOW_BOARD_DEPLOY=true RZV_TARGET_HOST=<RDK_IP> board/ca55/deploy_ros.sh`.)

What this does:
- **Host ELF arch gate:** refuses to ship non-`aarch64` `.so` libraries.
- Stops ROS services (`ros2-gesture`, `active-track`, `px4-follower`, `px4-follower-enable`).
- Purges retired packages (`active_track_msgs`, `gesture_msgs`), extracts over `/home/root/ros2_ws/install` (uses `tar+scp`, no `rsync`), and restarts services.
- Verifies new interface types (`rzv2h_perception_2d_msgs/msg/Track2D`, `rzv2h_hri_msgs/msg/GestureObservation`) resolve.

### 10.3 One-Shot Board Preparation (Alternative)
```bash
./prepare_board.sh --host <RDK_IP> all      # CR8 + CA55 + ROS 2 over SSH
sudo ./prepare_board.sh --sdcard /dev/sdX all  # direct to SD card
./prepare_board.sh --host <RDK_IP> check    # inspect host artifacts vs board
```

---

## 12. Linux systemd Services & Networking

All unit definitions, drop-ins, helper scripts, and environment files live in [`board/ca55/systemd/`](../../board/ca55/systemd/).

### Service & Drop-In Matrix

| Unit / File | Role |
|---|---|
| `custom_xrce_agent.service` | Core OpenAMP/RPMsg ↔ DDS bridge, V4L2 camera capture, DRP-AI inference, and GStreamer H.264 streaming. |
| `custom_xrce_agent.service.d/fastdds-version.conf` | Sets `LD_LIBRARY_PATH=/home/root/agent_libs` (FastDDS 3.6.1). |
| `custom_xrce_agent.service.d/fastdds-lo.conf` + `fastdds_lo.xml` | Restricts FastDDS traffic to loopback (`127.0.0.1` UDPv4) so Wi-Fi multicast does not hurt latency. |
| `custom_xrce_agent.service.d/cpu-affinity.conf` | Pins agent / inference / DDS threads across CA55 cores. |
| `custom_xrce_agent.service.d/ros2-gesture-shm.conf` | Sets `Wants=ros2-gesture.service` and `RZV_SHM_REQUIRED=1`. |
| `ros2-gesture.service` | Launches `rzv2h_bringup_drone gesture.launch.py classifier:=true bridge:=false pose_source:=shm`. |
| `active-track.service` | Starts `detection_bridge`, `tracker`, `selector`, `qgc_track_bridge`, and `rec_trigger` (`start_active_track.sh`). |
| `px4-follower.service` | Runs `px4_follower` node (OFFBOARD setpoints from `/active_track/target`). |
| `px4-follower-enable.service` | Runs `px4-follower-enable.py` supervisor to gate follower engagement. |
| `hand-gesture.service` | Hand-gesture controller unit (`start_hand_gesture.sh`, `hand-gesture.env`). |
| `demo-arbiter.path` / `demo-arbiter.service` | Watches demo mode and switches active controller stacks (`demo-arbiter.sh`). |
| `cpu-performance.service` | Sets CA55 CPU governor to `performance`. |
| `udhcpc-wlu1.service` | Starts DHCP client on `wlu1` Wi-Fi interface. |

> [!WARNING]
> **Avoid competing setpoint publishers!** `gesture_controller`, `px4_follower`, and `hand_attitude` can all publish `/fmu/in/trajectory_setpoint` / `/fmu/in/offboard_control_mode`. Keep only **one** control stack enabled for any run.

### Install & Enable Services on the Board
```bash
# Copy unit files, drop-ins, env, and helper scripts
scp board/ca55/systemd/*.service board/ca55/systemd/*.path root@<RDK_IP>:/etc/systemd/system/
scp -r board/ca55/systemd/custom_xrce_agent.service.d root@<RDK_IP>:/etc/systemd/system/
scp board/ca55/systemd/custom_xrce_agent.env root@<RDK_IP>:/etc/default/custom_xrce_agent
scp board/ca55/systemd/fastdds_lo.xml root@<RDK_IP>:/home/root/fastdds_lo.xml
scp board/ca55/systemd/xrce_agent_start.sh root@<RDK_IP>:/usr/bin/xrce-agent-start

# Enable core services on board
ssh root@<RDK_IP> '
  chmod +x /usr/bin/xrce-agent-start
  systemctl daemon-reload
  systemctl enable --now cpu-performance.service custom_xrce_agent.service
  systemctl enable --now ros2-gesture.service   # if using gesture SHM pipeline
'
```

### Key `/etc/default/custom_xrce_agent` Settings
```ini
QGC_IP_CANDIDATES=192.168.1.101    # Host PC IP running QGroundControl (required for AI camera thread to start!)
QGC_PROBE_ENABLED=0
QGC_CODEC=h264                     # h264 or h265
QGC_BITRATE=2000000                # 2 Mbps optimal for 640x480 @ 30fps
QGC_IDR_INTERVAL=3
AI_CAMERA=/dev/video0
CAM_WIDTH=640
CAM_HEIGHT=480
CAM_FPS=30
AI_MODEL=/home/root/ai_models/yolov8s_pose_wo_post
AI_MODEL_FALLBACK=/home/root/ai_models/yolov8n
HAND_MODEL=/home/root/ai_models/hand_landmark_drpai
HAND_MODEL_YOLOX=/home/root/ai_models/yolox_hand
TVM_NUM_THREADS=1                  # Mandatory: keep CPU free for H.264 encoder
```

---

## 13. Video Streaming (GStreamer → QGroundControl)

When `QGC_IP_CANDIDATES` is set, `CustomXRCEAgent` automatically opens `/dev/video0`, runs DRP-AI inference, draws overlays, encodes via Renesas OMX hardware (`omxh264enc`), and sends RTP/UDP to port `5600`.

1. **QGroundControl settings:** **Application Settings → Video** → Source: `UDP h.264 Video Stream` (or `h.265`), UDP Port: `5600`.
2. **Standalone GStreamer test on the board** (bypasses the agent to verify camera + encoder):
   ```bash
   gst-launch-1.0 -e \
     v4l2src device=/dev/video0 ! \
     "video/x-raw,width=640,height=480,framerate=30/1" ! \
     videoconvert ! "video/x-raw,format=I420" ! \
     omxh264enc target-bitrate=2000000 control-rate=variable ! \
     "video/x-h264,stream-format=byte-stream,profile=main" ! \
     h264parse ! rtph264pay config-interval=1 pt=96 ! \
     "application/x-rtp,media=video,encoding-name=H264,payload=96" ! \
     udpsink host=<QGC_PC_IP> port=5600 sync=false
   ```
3. **Verify on PC without QGC:**
   ```bash
   ffplay -fflags nobuffer -flags low_delay -i board/ca55/tools/qgc_stream_receiver.sdp
   ```
   (Allow UDP `5600` inbound in your host firewall.)

---

## 14. End-to-End Verification Checklist

### Boot & CR8 Handshake (Serial Console / RTT)
- Serial console prints `Loaded env from boot/uEnv.txt` (if using `uEnv.txt`) and `cr8_ready` (not `cr8_handshake_timeout`).
- No `mali 14850000.gpu: __pm_clk_enable ... error -108` in `dmesg`.
- Extract SEGGER RTT address for live CR8 logs:
  ```bash
  ./extract_rtt_addr.sh Debug/rzv2h_px4_freertos.map
  ```

### Storage & DTB
```bash
lsblk -f /dev/mmcblk0                                           # p3 ext4 LABEL="drone-data" mounted at /drone-data
tr '\0' ' ' < /proc/device-tree/soc/gpu@14850000/clock-names    # gpu bus bus_ace (when using GPU overlay)
ls /proc/device-tree/soc/gpu@14850000/                          # no power-domains entry
```

### CA55 Agent & Canonical FastDDS
```bash
systemctl status custom_xrce_agent.service ros2-gesture.service
pid=$(pidof CustomXRCEAgent)
grep libfastdds /proc/$pid/maps                                 # must show /home/root/agent_libs/libfastdds.so.3.6.1.*
journalctl -b -u custom_xrce_agent.service -o cat | \
  grep -E 'Negotiated format|DRP-AI model|model ready|model failed|SHM queues|GST-H264'
```

### ROS 2 Topics
Always export the loopback FastDDS profile in interactive shells so CLI tools match the services:
```bash
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0
export FASTDDS_DEFAULT_PROFILES_FILE=/home/root/fastdds_lo.xml

ros2 node list
ros2 topic list -t
ros2 topic echo --once /fmu/out/vehicle_status
ros2 topic hz /active_track/detections
ros2 topic hz /perception/gestures
```

---

## 15. Common Build & Boot Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `toolchain mode=docker but CC/CXX/SDKTARGETSYSROOT not all set` | `RZV2H_AGENT_TOOLCHAIN_MODE=docker` leaked into shell | `unset RZV2H_AGENT_TOOLCHAIN_MODE` for Poky mode, or use `run_agent_docker_build.sh`. |
| `Poky env not found: /opt/toolchains/poky/3.1.31/...` | SDK installed at `/opt/poky/3.1.31` | `sudo ln -s /opt/poky/3.1.31 /opt/toolchains/poky/3.1.31`. |
| `platform checkout is dirty` | Uncommitted changes in `src/renesas-robotics-platform` | Run `ALLOW_DIRTY=1 ./compile.sh build` for local dev (commit/pin for release). |
| `undefined reference to SSL_*@OPENSSL_3.0.0` / `GLIBC_2.3x` | Stale `build_micro_xrce_canonical/` built with another toolchain | `CLEAN_XRCE_SUPERBUILD=1 ./tools/build_app.sh agent`. |
| `PermissionError: 'board/ca55/deploy_ca55.sh'` | Execute bits stripped from files | `git diff --summary \| awk '/mode change 100755 => 100644/ {print $NF}' \| xargs -r chmod +x`. |
| Camera thread never starts | `--qgc-ip` / `QGC_IP_CANDIDATES` is empty | Set `QGC_IP_CANDIDATES=<PC_IP>` in `/etc/default/custom_xrce_agent`. |
| DRP-AI inference never runs | Agent is in `normal` demo mode | Switch to an inference mode (e.g., `active_track` or `hand_tilt`). |
| DRP-AI model loads but outputs garbage / fails silently | Unpatched translator base address (`0x2400000000`) | Run `tools/drpai/patch_base_addr.py` on `deploy.so`. |
| `ros2 topic list` works but topics stay silent in SSH shell | Missing loopback FastDDS env var | `export FASTDDS_DEFAULT_PROFILES_FILE=/home/root/fastdds_lo.xml`. |
| Cold-boot kernel panic in `mm_core_init` | `CONFIG_PROVE_LOCKING=y` in Yocto 6.10 kernel | Keep `panic=1` in `bootargs`; long-term fix: disable lockdep in kernel config. |
| USB camera lag / xHCI DMA errors | YUYV saturates AXI bus (~18.4 MB/s) | Agent prefers MJPEG automatically; confirm with `v4l2-ctl --list-formats-ext` and `dmesg \| grep xhci`. |

---

## 16. Related Repository Documentation

- [COMPILE.md](COMPILE.md) — Detailed build troubleshooting log
- [SETUP.md](SETUP.md) — Initial toolchain & Yocto U-Boot setup
- [SD_CARD_SERVICES_SETUP.md](SD_CARD_SERVICES_SETUP.md) — Partitions & systemd quick setup
- [SD_CONFIG.md](SD_CONFIG.md) — `config.txt` / `extras.txt` runtime configuration
- [storage.md](../storage.md) — Full SD card manifest & FastDDS coexistence notes
- [UBOOT_UENV_TXT.md](../UBOOT_UENV_TXT.md) — Stock `/boot/uEnv.txt` boot configuration
- [UBOOT_FW_ENV_TOOLS.md](../UBOOT_FW_ENV_TOOLS.md) — `libubootenv` static cross-build & SPI flash risks
- [DTB_GPU_OVERLAY.md](../DTB_GPU_OVERLAY.md) — Mali GPU clock/power-domain overlay fix
- [QGC_VIDEO_STREAMING_SETUP.md](../Demo/QGC_VIDEO_STREAMING_SETUP.md) — H.264 streaming to QGroundControl
- [ROS2 CA55 Application.md](../ros2_application/ROS2%20CA55%20Application.md) — Node/topic graph & packages
- [ROS2 Gesture Service.md](../ros2_application/ROS2%20Gesture%20Service.md) — `ros2-gesture.service` & SHM pipeline
- [DRP-AI Model Dependencies.md](../ros2_application/DRP-AI%20Model%20Dependencies.md) — Pose vs hand models
- [debugging.md](../debugging.md) — SEGGER RTT & J-Link GDB debugging
