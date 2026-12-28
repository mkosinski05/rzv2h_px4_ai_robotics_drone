The probe and init don't run in the thread that executes `bno055 start`. `module_start()` hands them to the I2C bus's work-queue thread and waits for at most 500 ms. So there are two stacks. Line numbers are from your current tree; I traced them in the source, not with live breakpoints.

### Thread 1: `PX4_Starter` runs the boot script and waits

```
px4_task_thread                       src/runtime/main_task_entry.c:618   (task "PX4_Starter", prio 20)
 rzv_px4_run_script("/etc/init.d/rc.board_defaults")      main_task_entry.c:628
  run_embedded_rc_board_defaults      px4_startup_shim.cpp:180  (step 4: rcS, :225)
   run_command_list                   px4_startup_shim.cpp:84 -> :155
    rzv_px4_run_command("bno055 -I -b 7 -a 0x28 -R 0 start")  px4_startup_shim.cpp:339 -> :364
     px4_daemon::Pxh::process_line    px4/.../px4_daemon/pxh.cpp:113  (calls the app's main directly)
      bno055_main                     bno055/bno055_main.cpp:79
       I2CSPIDriver<BNO055>::module_start            i2c_spi_buses.h:333
        I2CSPIDriverBase::module_start               i2c_spi_buses.cpp:603
         device_bus_to_wq(bus 7)  -> wq:hp_default   i2c_spi_buses.cpp:639 (bus 7 isn't in PX4's I2C0..I2C4 table)
         WorkItemSingleShot initializer(...)         i2c_spi_buses.cpp:644
         initializer.ScheduleNow()                   :645   -> hands the work to Thread 2
         initializer.wait_for(500 ms)                :649   <- blocks here
         (on success: the instance is added to i2c_spi_module_instances)
```

### Thread 2: `wq:hp_default` does the instantiation, probe and init

```
px4::WorkQueueRunner -> px4::WorkQueue::Run          WorkQueue.cpp:191
 px4::WorkItemSingleShot::Run                        WorkItemSingleShot.cpp:100
  initializer_trampoline                             i2c_spi_buses.cpp:597 -> :600
   I2CSPIDriver<BNO055>::instantiate_default         i2c_spi_buses.h:366
    new BNO055(config)                               BNO055.cpp:67   (devid bus=7 addr=0x28)
    BNO055::init                                     BNO055.cpp:80   (called at i2c_spi_buses.h:375)
     device::I2C::init                               lib/drivers/device/rzv/I2C.cpp:49
      ::open("/dev/i2c...")                          rzv/I2C.cpp:53
      BNO055::probe                                  BNO055.cpp:139  (called at rzv/I2C.cpp:60)
       BNO055::RegisterRead(CHIP_ID)                 BNO055.cpp:190
        [I2C transfer path, below]
     BNO055::Configure                               BNO055.cpp:100  (chip id, page 0, CONFIG, PWR normal, MAG-only, read back)
     ScheduleOnInterval(50 ms)                       BNO055.cpp:96   <- polling starts here
```

### The I2C transfer path (each register read or write)

```
device::I2C::transfer                 rzv/I2C.cpp:77  (msgv[].addr = get_device_address() = 0x28; ioctl :111)
 ioctl -> posix_ioctl_stub.c:185 -> px4_ioctl (cdev_platform.cpp:1092)
  rzv I2C cdev ioctl(I2C_RDWR)        rzv_i2c_cdev.cpp:85 -> :138
   rzv_i2c_backend_transfer           i2c_fsp_backend.c:712
    rzv_i2c_process_message           i2c_fsp_backend.c:589
     rzv_i2c_select_address           :495 -> R_SCI_B_I2C_SlaveAddressSet(0x28)
     R_SCI_B_I2C_Write / R_SCI_B_I2C_Read          :648-658
     rzv_i2c_wait_for_event           :211  (ISR callback + semaphore, 100 ms timeout)
```

After init, `BNO055::RunImpl` (BNO055.cpp:164) should run on `wq:hp_default` every 50 ms. The `cr8_bno055_poll.py` script I sent last time checks exactly that; it's still worth running.

### A bug this exposed, now fixed

The probe and init must finish inside that 500 ms window. If they overrun, `module_start()` stops waiting and returns. The work item, still running on Thread 2, then writes its result into Thread 1's stack memory, which by then has been reused. My earlier change let the probe retry for up to about 1 s. Your board escaped because the chip answered on the first try.

I cut it to 3 attempts, 30 ms apart, with no wait after the last one. Worst case for the whole init is now about 105 ms of sleeps plus transfer time, and the comment in [BNO055.cpp:57](px4/src/drivers/magnetometer/bosch/bno055/BNO055.cpp#L57) explains why.

### Build status

The code compiled, and the new ELF and binaries are in `Debug/`. But **`compile.sh` failed its firmware check, and `deploy-cr8` will refuse these binaries.** The check compares PX4's library member list against a recorded reference (`FW_GATE_MANIFEST_REF` in [compile.sh:609](compile.sh#L609)). The only difference is the two BNO055 objects: 514 + 2 = 516 members, and without those two the checksum matches the reference exactly. The script asks you to update that reference deliberately, so I left it alone. You can do either of these:
- **Accept BNO055 permanently:** set the reference to `4b22f019f74c8e5072af03cce3606007` and add a "Manifest history" line, like the ICM45686/BMM150 one. I can make that edit if you want.
- **Deploy once without changing it:** run `RZV_FW_GATE_OVERRIDE=1 ./compile.sh deploy-cr8`.

The snapshot also showed that **BMM150, BMP388 and INA228 are not running**, although they're on the same I2C7 bus in `rcS`. That's a separate problem from BNO055, and their start-up follows the same call path. Once the new firmware is deployed, a breakpoint on `I2CSPIDriverBase::module_start` would show why each of those three fails.