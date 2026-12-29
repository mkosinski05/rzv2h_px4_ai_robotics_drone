# SD Card Partitions & Systemd Services Setup Guide

This guide explains how storage partitions and systemd autonomy services are configured on the **micro-SD card** for the Renesas RZ/V2H Drone.

---

## 1. SD Card Partition Architecture

The SD card contains three distinct partitions:

```
┌────────────────────────────────────────────────────────────────────────┐
│                        Micro-SD Card (/dev/mmcblk0)                    │
├───────────────┬───────────────────────────────┬────────────────────────┤
│ Partition 1   │ Partition 2 (p2)              │ Partition 3 (p3)       │
│ mmcblk0p1     │ mmcblk0p2                     │ mmcblk0p3              │
│ FAT32 (~64MB) │ ext4 (Root Filesystem)        │ ext4 (Persistent Data) │
│               │ Mount: /                      │ Mount: /drone-data     │
├───────────────┼───────────────────────────────┼────────────────────────┤
│ U-Boot binary │ • Linux kernel & DTB (/boot)  │ • PX4 BSON parameters  │
│ Bootloader    │ • CR8 firmware binaries       │ • /drone-data/cr8_data/│
│ environment   │   (/boot/cr8_data/*.bin)      │   etc/config.txt       │
│               │ • CA55 systemd services       │   (Runtime params)     │
│               │ • ROS 2 workspace & AI models │ • Flight ULog logs     │
│               │ • /etc/default/config files   │                        │
└───────────────┴───────────────────────────────┴────────────────────────┘
```

---

## 2. Partition 3 Setup (`/drone-data`)

PX4 parameters persist in Partition 3 (`mmcblk0p3`). If using a fresh Yocto SD card image, Partition 3 must be created once:

### Step 1: Create and Format Partition 3 (on the running board)
```bash
# Check existing partitions
lsblk /dev/mmcblk0

# Create partition 3 using fdisk if only p1 and p2 exist
# (Or use the automated script from storage.md)
fdisk /dev/mmcblk0 << 'EOF'
n
p
3


w
EOF

partprobe /dev/mmcblk0
mkfs.ext4 -L drone-data -O ^metadata_csum /dev/mmcblk0p3
```

### Step 2: Configure Automount in `/etc/fstab`
```bash
mkdir -p /drone-data
grep -q ' /drone-data ' /etc/fstab || \
  echo 'LABEL=drone-data  /drone-data  ext4  defaults,noatime,nofail,commit=5  0  2' >> /etc/fstab
mount /drone-data
```

### Step 3: Populate PX4 Parameters (`config.txt`)
Create the directory structure and write the runtime parameter file:
```bash
mkdir -p /drone-data/cr8_data/etc

cat << 'EOF' > /drone-data/cr8_data/etc/config.txt
# Hand Gesture / Offboard parameters
param set COM_FORCE_OF_ARM 1
param set COM_OF_NOEST      1
param set COM_OBL_RC_ACT    7
param set COM_OF_LOSS_T     0.5
param set COM_FLTMODE6      7
EOF
```
> **Note:** Parameters in `config.txt` are parsed by U-Boot at cold boot and loaded directly into CR8 memory at address `0x41720008`.

---

## 3. Systemd Autonomy Services on Partition 2 (`/`)

The CA55 Linux environment runs three cooperating systemd services for AI vision and PX4 integration.

### Service Matrix

| Service Unit | File Location | Role |
| :--- | :--- | :--- |
| **`custom_xrce_agent.service`** | `/etc/systemd/system/custom_xrce_agent.service` | Bridges DDS topics between ROS 2 (CA55) and PX4 (CR8) via OpenAMP; runs camera ingestion & DRP-AI inference. |
| **`qgc_track_bridge.service`** | `/etc/systemd/system/qgc_track_bridge.service` | Re-publishes agent DMOD broadcasts to ROS 2 topics `/hand_attitude/force_offboard` and arm permits. |
| **`hand_attitude.service`** | `/etc/systemd/system/hand_attitude.service` | Runs the active hand-attitude OFFBOARD controller node. |

---

## 4. Step-by-Step Installation of Services

All service definitions are provided in [`board/ca55/systemd/`](../board/ca55/systemd/).

To install and activate them on the RDK board:

```bash
# 1. Copy service units and environment templates to /etc/systemd/system/
cp board/ca55/systemd/custom_xrce_agent.service /etc/systemd/system/
cp board/ca55/systemd/custom_xrce_agent.env     /etc/default/custom_xrce_agent
cp -r board/ca55/systemd/custom_xrce_agent.service.d /etc/systemd/system/

# Copy helper scripts and binaries
cp board/ca55/systemd/xrce_agent_start.sh /usr/bin/xrce_agent_start.sh
chmod +x /usr/bin/xrce_agent_start.sh

# 2. Reload systemd daemon
systemctl daemon-reload

# 3. Enable and start the agent service
systemctl enable --now custom_xrce_agent.service

# 4. Enable Hand Demo services (Mutually exclusive with active-track)
systemctl disable --now active-track.service 2>/dev/null || true
```

---

## 5. Verifying Service Health

### Check Service Status
```bash
systemctl status custom_xrce_agent.service
```
Expected output: `Active: active (running)`.

### View Live Logs
```bash
journalctl -u custom_xrce_agent.service -f
```
Look for the following milestone lines:
- `[xrce-agent-start] Starting CustomXRCEAgent`
- `DRP-AI pipeline ready`
- `VirtIO / OpenAMP connected on core 2`

### Inspect ROS 2 Topics
Confirm that the bridge is forwarding topics between CA55 and CR8:
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
```
You should see:
```
/fmu/in/offboard_control_mode
/fmu/in/vehicle_attitude_setpoint
/fmu/in/vehicle_command
/fmu/out/vehicle_status
/fmu/out/vehicle_attitude
```
