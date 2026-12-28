# RZ/V2H RDK Cortex-R8 (CR8) Attach Debugging Guide (`JLinkGDBServerCLExe` & VS Code)

This guide documents how to attach to an already-running Cortex-R8 (CR8) core (`R9A09G057H44_R8_0`) on the Renesas RZ/V2H RDK after U-Boot loads the firmware from `/boot/cr8_data`, using `JLinkGDBServerCLExe` and `arm-none-eabi-gdb` on Linux, and how to run GDB attach debugging inside VS Code without resetting or re-flashing the target.

---

## 1. Key Concepts & Port Roles

- **Target & Core:** Renesas RZ/V2H Cortex-R8 (`R9A09G057H44_R8_0`) over SWD at `1.80 V` using SEGGER J-Link (`JLinkGDBServerCLExe`).
- **Attach Without Reset/Reload:** Because U-Boot loads and starts the CR8 binary from `/boot/cr8_data` (while Linux runs on CA55), attach debugging uses `-noreset` and `-nohalt` and skips image downloads (`load` / `monitor reset`) so the live CR8 execution state is preserved.
- **Port `2331` (`127.0.0.1:2331`):** GDB remote debugging port used by `arm-none-eabi-gdb` (`target remote 127.0.0.1:2331`). It carries GDB protocol traffic over localhost—not SWO data.
- **USB / SWD vs. SWO & RTT:**
  - USB carries host-to-J-Link probe traffic (`-select USB`).
  - Port `2332` is SWO raw output (not used as a Cortex-M SWO stream on CR8 here).
  - Port `2333` is Telnet terminal I/O.
  - Port `19021` is SEGGER RTT Telnet output (used for CR8/PX4 logs via `nc 127.0.0.1 19021`).

---

## 2. Terminal Workflow Using `JLinkGDBServerCLExe` and `arm-none-eabi-gdb`

### Step 1 — Start `JLinkGDBServerCLExe` (Terminal 1)

Run the command-line GDB server in attach mode and leave this window running:

```bash
/opt/SEGGER/JLink/JLinkGDBServerCLExe \
  -nogui \
  -select USB \
  -device R9A09G057H44_R8_0 \
  -if SWD \
  -speed 4000 \
  -noreset \
  -nohalt \
  -port 2331 \
  -swoport 2332 \
  -telnetport 2333 \
  -RTTTelnetPort 19021 \
  -LocalhostOnly 1
```

Wait until it prints:

- `Connected to target`
- `Waiting for GDB connection...`

Do **not** type GDB commands into the `JLinkGDBServerCLExe` window.

### Step 2 — Launch `arm-none-eabi-gdb` (Terminal 2)

Use the e² studio `arm-none-eabi-gdb` binary (which avoids `libncursesw.so.5` missing-library errors seen with the `PATH` binary on Ubuntu 24.04) and pass the `.elf` matching the binary in `/boot/cr8_data`:

```bash
/home/zkmike/.eclipse/com.renesas.platform_1458492943/DebugComp/RZ/arm-none-eabi-gdb \
  Debug/rzv2h_px4_freertos.elf
```

### Step 3 — Attach, Inspect, Step, and Resume at `(gdb)`

Run commands at the `(gdb)` prompt in Terminal 2:

```gdb
set pagination off
target remote 127.0.0.1:2331
info registers pc cpsr
bt 10
```

To step through code once halted at a breakpoint or stop point:

- `next` (`n`): Step over function calls to the next source line.
- `step` (`s`): Step into a called function.
- `list` (`l`): Display surrounding source lines.
- `continue` (`c`): Resume execution (important before detaching/exiting so CR8 tasks and real-time loops are not left halted).
- `detach`: Detach cleanly from the target.

---

## 3. VS Code Integration (`tasks.json` and `launch.json`)

### `.vscode/tasks.json`

Ensure the background server task uses `/opt/SEGGER/JLink/JLinkGDBServerCLExe` with `-noreset` and `-nohalt`, and the terminal attach test uses `/home/zkmike/.eclipse/com.renesas.platform_1458492943/DebugComp/RZ/arm-none-eabi-gdb` and `Debug/rzv2h_px4_freertos.elf`:

```json
{
  "version": "2.0.0",
  "tasks": [
    {
      "label": "Build",
      "type": "shell",
      "command": "bash",
      "args": [
        "-c",
        "${workspaceFolder}/compile.sh build --jobs 4 && cmake --build ${workspaceFolder}/Debug --target memory_layout_check"
      ],
      "group": {
        "kind": "build",
        "isDefault": true
      },
      "presentation": {
        "echo": true,
        "reveal": "silent",
        "focus": false,
        "panel": "shared",
        "clear": true
      },
      "problemMatcher": ["$gcc"]
    },
    {
      "label": "Rebuild",
      "type": "shell",
      "command": "bash",
      "args": [
        "-c",
        "${workspaceFolder}/compile.sh rebuild --jobs 4 && cmake --build ${workspaceFolder}/Debug --target memory_layout_check"
      ],
      "group": "build",
      "presentation": {
        "echo": true,
        "reveal": "silent",
        "focus": false,
        "panel": "shared",
        "clear": true
      },
      "problemMatcher": ["$gcc"]
    },
    {
      "label": "Show ccache stats",
      "type": "shell",
      "command": "ccache",
      "args": ["--show-stats"],
      "group": "build",
      "presentation": {
        "echo": true,
        "reveal": "silent",
        "focus": false,
        "panel": "shared"
      }
    },
    {
      "label": "CR8: J-Link GDB Server (attach)",
      "type": "process",
      "command": "/opt/SEGGER/JLink/JLinkGDBServerCLExe",
      "args": [
        "-nogui",
        "-select", "USB",
        "-device", "R9A09G057H44_R8_0",
        "-if", "SWD",
        "-speed", "4000",
        "-noreset",
        "-nohalt",
        "-port", "2331",
        "-swoport", "2332",
        "-telnetport", "2333",
        "-RTTTelnetPort", "19021",
        "-LocalhostOnly", "1"
      ],
      "isBackground": true,
      "problemMatcher": {
        "owner": "jlink-gdb-server",
        "pattern": {
          "regexp": "^__JLINK_NEVER_MATCHES__$",
          "file": 1,
          "location": 2,
          "message": 3
        },
        "background": {
          "activeOnStart": true,
          "beginsPattern": "(SEGGER J-Link GDB Server|Connecting to J-Link)",
          "endsPattern": "Waiting for GDB connection"
        }
      },
      "presentation": {
        "echo": true,
        "reveal": "always",
        "focus": false,
        "panel": "dedicated"
      }
    },
    {
      "label": "CR8: Stop J-Link GDB Server",
      "type": "shell",
      "command": "pkill -x JLinkGDBServerC; sleep 1; true",
      "presentation": {
        "echo": false,
        "reveal": "silent",
        "focus": false,
        "panel": "shared"
      },
      "problemMatcher": []
    },
    {
      "label": "CR8: Restart J-Link GDB Server (attach)",
      "dependsOn": [
        "CR8: Stop J-Link GDB Server",
        "CR8: J-Link GDB Server (attach)"
      ],
      "dependsOrder": "sequence",
      "problemMatcher": []
    },
    {
      "label": "CR8: RTT Console",
      "type": "shell",
      "command": "while true; do nc 127.0.0.1 19021; sleep 1; done",
      "isBackground": true,
      "presentation": {
        "echo": true,
        "reveal": "always",
        "focus": false,
        "panel": "dedicated"
      },
      "problemMatcher": []
    },
    {
      "label": "CR8: Attach test (gdb in terminal)",
      "type": "process",
      "command": "/home/zkmike/.eclipse/com.renesas.platform_1458492943/DebugComp/RZ/arm-none-eabi-gdb",
      "args": [
        "-nx",
        "${workspaceFolder}/Debug/rzv2h_px4_freertos.elf",
        "-ex", "set pagination off",
        "-ex", "target remote 127.0.0.1:2331",
        "-ex", "info registers pc cpsr",
        "-ex", "bt 10"
      ],
      "presentation": {
        "echo": true,
        "reveal": "always",
        "focus": true,
        "panel": "dedicated"
      },
      "problemMatcher": []
    }
  ]
}
```

### `.vscode/launch.json`

Use `"request": "attach"` on the `cppdbg` configuration pointing to `"miDebuggerServerAddress": "127.0.0.1:2331"` and `"/home/zkmike/.eclipse/com.renesas.platform_1458492943/DebugComp/RZ/arm-none-eabi-gdb"`, without sending `load` or `monitor reset`:

```json
{
  "version": "0.2.0",
  "configurations": [
    {
      "name": "CR8: Attach (J-Link, no reset/load)",
      "type": "cppdbg",
      "request": "attach",
      "program": "${workspaceFolder}/Debug/rzv2h_px4_freertos.elf",
      "cwd": "${workspaceFolder}",
      "MIMode": "gdb",
      "miDebuggerPath": "/home/zkmike/.eclipse/com.renesas.platform_1458492943/DebugComp/RZ/arm-none-eabi-gdb",
      "miDebuggerServerAddress": "127.0.0.1:2331",
      "preLaunchTask": "CR8: Restart J-Link GDB Server (attach)",
      "postDebugTask": "CR8: Stop J-Link GDB Server",
      "stopAtConnect": true,
      "externalConsole": false,
      "logging": {
        "engineLogging": true,
        "trace": true,
        "traceResponse": true
      },
      "setupCommands": [
        {
          "description": "No pager",
          "text": "set pagination off",
          "ignoreFailures": true
        }
      ],
      "postRemoteConnectCommands": [
        {
          "description": "Point J-Link RTT at _SEGGER_RTT",
          "text": "eval \"monitor exec SetRTTAddr %p\", &_SEGGER_RTT",
          "ignoreFailures": true
        }
      ]
    }
  ]
}
```

---

## 4. Operational Notes & Troubleshooting

- **Keep CR8 Running Before Attach:** Confirm U-Boot/Linux has booted and started the CR8 image from `/boot/cr8_data` before starting the attach session.
- **Avoid Halting Live Loops Indefinitely:** Halting or single-stepping a live FreeRTOS/PX4 core pauses tasks and interrupts on that core; resume (`continue`) promptly to avoid timing or watchdog issues.
- **Verify ELF & Symbol Match:** Ensure `${workspaceFolder}/Debug/rzv2h_px4_freertos.elf` matches the firmware loaded from `/boot/cr8_data`.
- **Single Probe Owner:** Do not run `cortex-debug` or e² studio simultaneously on the same J-Link probe/port.


# Appendix
## Example 

```bash
(base) zkmike@Tardis-home:~/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4$ /home/zkmike/.eclipse/com.renesas.platform_1458492943/DebugComp/RZ/arm-none-eabi-gdb \
-batch -nx /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/Debug/rzv2h_px4_freertos.elf \
-ex "set pagination off" -ex "set remotetimeout 10" -ex "target remote 127.0.0.1:2331" -x \ /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/tools/debug/cr8_bno055_diag.py 2>&1 | head -150 \
matrix::Matrix<float, 24u, 1u>::operator() (this=0x408ccee4 <ucHeap+806628>, i=18, j=0) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4/src/lib/matrix/matrix/Matrix.hpp:100
100                     assert(j < N);
```

========================================================================
1. Uptime
========================================================================
xTickCount = 4005332 ticks (1 tick = 1 ms) -> 4005.3 s since CR8 start

========================================================================
2. PX4 I2C/SPI driver instances (i2c_spi_module_instances)
========================================================================
Python Exception <class 'ValueError'>: embedded null character
Error occurred in Python: embedded null character

(base) zkmike@Tardis-home:~/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4$ /home/zkmike/.eclipse/com.renesas.platform_1458492943/DebugComp/RZ/arm-none-eabi-gdb -batch -nx /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/Debug/rzv2h_px4_freertos.elf -ex "set pagination off" -ex "set remotetimeout 10" -ex "target remote 127.0.0.1:2331" -x /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/tools/debug/cr8_bno055_diag.py 2>&1 | head -250
0x4100a540 in xQueueSemaphoreTake (xQueue=xQueue@entry=0x41223230 <filemutex+4>, xTicksToWait=<optimized out>) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/rzv/aws/FreeRTOS/FreeRTOS/Source/queue.c:1591
1591            configASSERT( !( ( xTaskGetSchedulerState() == taskSCHEDULER_SUSPENDED ) && ( xTicksToWait != 0 ) ) );

========================================================================
1. Uptime
========================================================================
xTickCount = 4322845 ticks (1 tick = 1 ms) -> 4322.8 s since CR8 start

========================================================================
2. PX4 I2C/SPI driver instances (i2c_spi_module_instances)
========================================================================
  bno055         bus=7  addr=0x28 option=I2CSPIBusOption::I2CInternal
  icm45686       bus=0  addr=0x00 option=I2CSPIBusOption::SPIInternal
  icm45686       bus=0  addr=0x00 option=I2CSPIBusOption::SPIInternal
  icm45686       bus=0  addr=0x00 option=I2CSPIBusOption::SPIInternal

========================================================================
3. Perf counters mentioning bno055 / i2c / bmm150
========================================================================
  bno055: comms errors                     PC_COUNT count=0

========================================================================
4. I2C backend (i2c_fsp_backend.c)
========================================================================
  g_i2c_current_addr       = 0x28
  g_i2c_last_error_addr    = 0xffff
  g_i2c_recovery_count     = 0x0

========================================================================
5. FreeRTOS tasks (state, name, functions found on the task stack)
========================================================================
  [RUNNING/READY             ] prio=29 wq:SPI0          <== CPU was here
  [RUNNING/READY             ] prio=28 wq:INS0         
        - math::WelfordMeanVector<float, 3u>::update(matrix::Vector<float, 3u> const&)
        - uORB::DeviceNode::copy(void*, unsigned int&)
        - matrix::Vector3<float>::Vector3(float, float, float)
        - sensors::VehicleIMU::UpdateGyro()
        - uORB::Subscription::updated()
        - uORB::SubscriptionInterval::updated()
        - rzv_hrt_absolute_time()
        - px4::ScheduledWorkItem::schedule_trampoline(void*)
        - sensors::VehicleIMU::Run()
        - xQueueGenericSend
        - px4::WorkQueue::Run()
        - px4::WorkQueueRunner(void*)
        - prvRunThread
        - prvTaskExitError
  [RUNNING/READY             ] prio=26 wq:nav_and_cont 
        - xTaskResumeAll
        - xQueueSemaphoreTake
        - px4_sem_wait(px4_sem_t*)
        - px4::WorkQueue::Run()
        - px4::WorkQueueRunner(void*)
        - prvRunThread
        - prvTaskExitError
        - Ekf::resetFlowFusion(estimator::flowSample const&)
        - Ekf::controlMagFusion(estimator::imuSample const&)
        - px4::WorkQueueRunner(void*)
  [RUNNING/READY             ] prio=23 wq:hp_default   
        - xTaskResumeAll
        - xQueueSemaphoreTake
        - px4_sem_wait(px4_sem_t*)
        - px4::WorkQueue::Run()
        - px4::WorkQueueRunner(void*)
        - prvRunThread
        - prvTaskExitError
  [RUNNING/READY             ] prio=16 wq:INS1         
        - xTaskResumeAll
        - xQueueSemaphoreTake
        - px4_sem_wait(px4_sem_t*)
        - px4::WorkQueue::Run()
        - px4::WorkQueueRunner(void*)
        - prvRunThread
        - prvTaskExitError
        - px4::ScheduledWorkItem::schedule_trampoline(void*)
  [RUNNING/READY             ] prio=0  wkr_hrt         
  [RUNNING/READY             ] prio=0  IDLE            
  [BLOCKED(delay/wait)       ] prio=0  mavlink_if0     
  [BLOCKED(delay/wait)       ] prio=0  mavrx_00        
  [BLOCKED(delay/wait)       ] prio=0  commander       
  [BLOCKED(delay/wait)       ] prio=0  gps             
  [BLOCKED(delay/wait)       ] prio=0  lpwork          
  [BLOCKED(delay/wait)       ] prio=0  hpwork          
  [BLOCKED(delay/wait)       ] prio=2  openamp_init    
        - xTaskResumeAll
        - vTaskDelay
        - openamp_background_init_task
        - prvTaskExitError
        - px4_logger_rpmsg_recv_callback
        - px4_logger_rpmsg_service_unbind
        - px4_uxrce_rpmsg_recv_callback
        - px4_uxrce_rpmsg_service_unbind
        - px4_rpmsg_recv_callback
        - px4_rpmsg_service_unbind
        - SysTick_Handler
        - rzv_runtime_gtm1_overflow_cb
        - rzv2_mhu_callback
        - rzv_spi_imu_callback
  [BLOCKED(delay/wait)       ] prio=0  dataman         
  [BLOCKED(delay/wait)       ] prio=0  uxrce_dds_clien 
  [BLOCKED(delay/wait)       ] prio=0  navigator       
  [SUSPENDED/BLOCKED-forever ] prio=22 Tmr Svc         
  [SUSPENDED/BLOCKED-forever ] prio=0  wq:manager      
        - xTaskResumeAll
        - xQueueSemaphoreTake
        - xTaskResumeAll
        - px4_sem_wait(px4_sem_t*)
        - BlockingQueue<px4::wq_config_t const*, 1u>::pop()
        - px4::WorkQueueManagerRun(int, char**)
        - entry_adapter(void*)
        - prvRunThread
        - prvTaskExitError
  [SUSPENDED/BLOCKED-forever ] prio=0  log_writer_file 
  [SUSPENDED/BLOCKED-forever ] prio=4  metal_ipi_task  
  [SUSPENDED/BLOCKED-forever ] prio=12 wq:lp_default   
        - xTaskResumeAll
        - xQueueSemaphoreTake
        - px4_sem_wait(px4_sem_t*)
        - px4::WorkQueue::Run()
        - px4::WorkQueueRunner(void*)
        - prvRunThread
        - prvTaskExitError
        - icp101xx_main(int, char**)
        - icp201xx_main(int, char**)
        - lps22hb_main(int, char**)
        - lps33hw_main(int, char**)
        - mpc2520_main(int, char**)
        - ms5611_main(int, char**)
        - cm8jl65_main(int, char**)
  [SUSPENDED/BLOCKED-forever ] prio=15 wq:INS2         
        - xTaskResumeAll
        - xQueueSemaphoreTake
        - px4_sem_wait(px4_sem_t*)
        - px4::WorkQueue::Run()
        - px4::WorkQueueRunner(void*)
        - prvRunThread
        - prvTaskExitError
        - ModuleBase<GPS>::run_trampoline(int, char**)
        - entry_adapter(void*)
        - px4::ScheduledWorkItem::schedule_trampoline(void*)
  [SUSPENDED/BLOCKED-forever ] prio=18 wq:ttyS6        
        - xTaskResumeAll
        - xQueueSemaphoreTake
        - px4_sem_wait(px4_sem_t*)
        - px4::WorkQueue::Run()
        - px4::WorkQueueRunner(void*)
        - prvRunThread
        - prvTaskExitError
        - ModuleBase<UxrceddsClient>::run_trampoline(int, char**)
        - entry_adapter(void*)
  [SUSPENDED/BLOCKED-forever ] prio=0  logger          
  [SUSPENDED/BLOCKED-forever ] prio=14 wq:mag_bias     
        - xTaskResumeAll
        - xQueueSemaphoreTake
        - px4_sem_wait(px4_sem_t*)
        - px4::WorkQueue::Run()
        - px4::WorkQueueRunner(void*)
        - prvRunThread
        - prvTaskExitError
  [SUSPENDED/BLOCKED-forever ] prio=18 wq:ttyS4        
        - xTaskResumeAll
        - xQueueSemaphoreTake
        - px4_sem_wait(px4_sem_t*)
        - px4::WorkQueue::Run()
        - px4::WorkQueueRunner(void*)
        - prvRunThread
        - prvTaskExitError
        - px4::ScheduledWorkItem::schedule_trampoline(void*)
  [SUSPENDED/BLOCKED-forever ] prio=30 wq:rate_ctrl    
        - xTaskResumeAll
        - xQueueSemaphoreTake
        - px4_sem_wait(px4_sem_t*)
        - px4::WorkQueue::Run()
        - px4::WorkQueueRunner(void*)
        - prvRunThread
        - prvTaskExitError
        - px4::ScheduledWorkItem::schedule_trampoline(void*)

========================================================================
5b. Backtrace of the task that was running when gdb halted the CPU
========================================================================
#0  0x4100a540 in xQueueSemaphoreTake (xQueue=xQueue@entry=0x41223230 <filemutex+4>, xTicksToWait=<optimized out>) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/rzv/aws/FreeRTOS/FreeRTOS/Source/queue.c:1591
#1  0x4101a658 in pthread_mutex_timedlock (mutex=0x4122322c <filemutex>, abstime=abstime@entry=0x0 <cdev::CDev::read(cdev::file_t*, char*, unsigned int)>) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/src/renesas-robotics-platform/cr8/freertos-port/posix-shim/FreeRTOS_POSIX_pthread_mutex.c:356
#2  0x4101a690 in pthread_mutex_lock (mutex=<optimized out>) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/src/renesas-robotics-platform/cr8/freertos-port/posix-shim/FreeRTOS_POSIX_pthread_mutex.c:279
#3  0x410fc836 in getFile (fd=5) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4/src/lib/cdev/posix/cdev_platform.cpp:747
#4  0x410fcfe2 in px4_ioctl (fd=5, cmd=1073834753, arg=1082864756) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4/src/lib/cdev/posix/cdev_platform.cpp:1092
#5  0x41009328 in ioctl (fd=5, request=1073834753) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4/boards/renesas/rzv/src/shim/px4/posix_ioctl_stub.c:185
#6  0x410f6a88 in device::SPI::transfer (this=0x408b33f8 <ucHeap+701432>, send=0x4089032c <ucHeap+557868> "\222", recv=0x4089032c <ucHeap+557868> "\222", len=3) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4/src/lib/drivers/device/rzv/SPI.cpp:112
#7  0x4115c40c in ICM45686::FIFOReadCount (this=0x408b33f8 <ucHeap+701432>) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4/src/drivers/imu/invensense/icm45686/ICM45686.cpp:603
#8  0x4115c46a in ICM45686::FIFORead (this=0x408b33f8 <ucHeap+701432>, timestamp_sample=@0x408905e8: 4323098071) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4/src/drivers/imu/invensense/icm45686/ICM45686.cpp:616
#9  0x4115bc98 in ICM45686::RunImpl (this=0x408b33f8 <ucHeap+701432>) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4/src/drivers/imu/invensense/icm45686/ICM45686.cpp:255
#10 0x4115d590 in I2CSPIDriver<ICM45686>::Run (this=0x408b3488 <ucHeap+701576>) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4/platforms/common/include/px4_platform_common/i2c_spi_buses.h:345
#11 0x410e44e6 in px4::WorkQueue::Run (this=0x40890658 <ucHeap+558680>) at /home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4/platforms/common/px4_work_queue/WorkQueue.cpp:191

========================================================================
6. Verdict
========================================================================
BNO055 driver instance EXISTS -> it is scheduled every 50 ms.
Check section 3: 'bno055: comms errors' rising = every poll fails on I2C.
[Inferior 1 (Remote target) detached]