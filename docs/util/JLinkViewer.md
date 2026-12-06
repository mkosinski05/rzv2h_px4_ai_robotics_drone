#segger #JLink #JlinkRDDViewer
### Get RTT Address
```bash
(base) zkmike@Tardis-home:~/workspace/YOCTO/RDK/rzv2h_drone_px4/Debug$ arm-none-eabi-nm rzv2h_px4_freertos.elf | grep _SEGGER_RTT
41801010 B _SEGGER_RTT
4116f0b0 t __SEGGER_RTT_printf_veneer
4116f0d8 t __SEGGER_RTT_printf_veneer
4116f0e0 t __SEGGER_RTT_Write_veneer
```
The exact address of your RTT Control Block is **`0x41801010`**.

Notice that `0x41801010` is located at `0x41800000`, which is typically in **System RAM / DDR / High SRAM** on the Renesas RZ/V2H platform. SEGGER J-Link’s automatic RTT search only scans lower internal SRAM ranges (around `0x20000000`), which is why RTT Viewer failed to find it automatically and fell back to stop mode.

### Step 1: Configure RTT Viewer with Exact Address

1. In **J-Link RTT Viewer**, go to **File -> Disconnect**, then **File -> Connect**.
2. Set the connection fields:
    - **Target Device:** `R9A09G057H44_R8_0`
    - **Target Interface:** `SWD`
    - **Interface Speed:** `4000 kHz`
    - **RTT Control Block:** Select **Address**
    - **Address:** Type `0x41801010` (or `41801010`)
3. Click **OK**.
    
### Step 2: Verify Magic String via JLinkExe (If Still No Logs)

If entering `0x41801010` in RTT Viewer still produces no output, verify that the Cortex-R8 core has initialized the buffer in RAM using `JLinkExe`:

1. Launch `JLinkExe` and connect:    
```bash 
    JLinkExe -device R9A09G057H44_R8_0 -if SWD -speed 4000 -autoconnect 1
```
2. Read the first 16 bytes at `0x41801010`:

```bash
    J-Link> mem32 0x41801010 4
```

#### How to Interpret `mem32` Output:

- **Success:** The first 16 bytes contain ASCII for `"SEGGER RTT"` (hex representation: `53 45 47 47 45 52 20 52 54 54`).
- **All Zeroes (`00000000`):**
    - Either PX4 hasn't executed `SEGGER_RTT_Init()` yet (e.g. CPU held in reset or early initialization loop).
    - Or the L1 Data Cache on Cortex-R8 holds the write in L1 Cache without updating physical RAM at `0x41801010`.

### Step 3: Cache Handling for `0x41801010`

Since L1 Data Cache is enabled on your Cortex-R8 (`Level-1 data cache enabled`), any CPU write to `0x41801010` will stay in L1 cache unless the memory region is configured as **Non-Cacheable** in the Cortex-R8 MPU.
If J-Link reads all zeroes at `0x41801010`:
Add an explicit cache clean / flush call after RTT writes in your code, or set the MPU region covering `0x41800000 - 0x41802000` to **Normal, Non-Cacheable** or **Device** memory during FreeRTOS / PX4 system startup.