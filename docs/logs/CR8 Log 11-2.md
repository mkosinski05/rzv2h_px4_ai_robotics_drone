

### Summary Table

|**Subsystem / Component**|**Parameter / Log Reference**|**Detected / Status**|**Operational Notes**|
|---|---|---|---|
|**OpenAMP / Inter-Processor Link**|`CR8 handshake: ready flag set`, `OpenAMP: waiting for CA55/Linux master`|**Active / Waiting**|Successfully initialized on the CR8 core; currently polling the virtio status memory region (`0x42F00000`) for the CA55 Linux master.|
|**I/O Worker / RPC**|`INFO [drivers_board] IOWorker: initialized`|**Active**|Async RPC worker initialized successfully with heap memory available.|
|**File System / MicroSD**|`WARN [drivers_board] Remote FS unavailable`|**Warning / Pending**|The remote file system mount point is currently unavailable, meaning parameters are falling back to default or deferred loading.|
|**IMU (Accelerometers 0–2)**|`CAL_ACC0_ID`, `CAL_ACC1_ID`, `CAL_ACC2_ID`|**Detected & Calibrated**|Three IMU accelerometer sensors are detected, assigned IDs, given a priority of `50`, and loaded with specific factory calibration offsets (`XOFF`, `YOFF`, `ZOFF`).|
|**IMU (Gyroscopes 0–2)**|`CAL_GYRO0_ID`, `CAL_GYRO1_ID`, `CAL_GYRO2_ID`|**Detected & Calibrated**|Three gyro sensors are detected, assigned priority `50`, and configured with active bias correction trims.|
|**Radio Control (RC) Inputs**|`RC1_MIN/MAX/TRIM` through `RC8`, `RC_INPUT_PROTO: 2`|**Configured**|18 channel inputs (`RC_CHAN_CNT`) configured with protocol `2`, mapping roll, pitch, throttle, yaw, flight modes, and switches.|
|**Battery Monitoring**|`BAT1_N_CELLS: 4`, `BAT1_CAPACITY: 5300 mAh`|**Configured**|Battery #1 configured for a 4-cell pack with a 5300 mAh capacity profile.|
|**GPS / Satellite Info**|`GPS_SAT_INFO: 1`|**Enabled**|Satellite info reporting enabled.|
-  JLinkRTT Log
	```
	00> CR8 handshake: ready flag set @ 0x41500000 = 0xDEADBEEF
	00> OpenAMP: watchdog task started
	00> OpenAMP: waiting for CA55/Linux master (polling virtio status @ 0x42F00000)
	00> [HEAP] before PX4_Starter creation: free=8382736 min-ever=8382736 largest=8382736 free-blocks=1
	00> [HEAP] after PX4_Starter creation: free=8103888 min-ever=8103888 largest=8103888 free-blocks=1
	00> INFO  [drivers_board] IOWorker: initialized
	00> INFO  [parameters] I/O worker initialized for async RPC (heap free: 8133232 bytes)
	00> 
	00> ______  __   __    ___ 
	00> | ___ \ \ \ / /   /   |
	00> | |_/ /  \ V /   / /| |
	00> |  __/   /   \  / /_| |
	00> | |     / /^\ \ \___  |
	00> \_|     \/   \/     |_/
	00> 
	00> px4 starting.
	00> 
	00> INFO  [px4_bootstrap] Parameter autosave enabled for /fs/microsd/params (load deferred)
	00> WARN  [drivers_board] Remote FS unavailable (open), skipping operations
	00> INFO  [px4_bootstrap] boot: running rc.board_defaults.cmds (factory params)
	00>   SYS_AUTOSTART: curr: 0 -> new: 4014
	00>   MAV_TYPE: curr: 0 -> new: 2
	00>   BAT1_N_CELLS: curr: 0 -> new: 4
	00>   BAT1_CAPACITY: curr: -1.0000 -> new: 5300.0000
	00>   CBRK_SUPPLY_CHK: curr: 0 -> new: 894281
	00>   CBRK_FLIGHTTERM: curr: 121212 -> new: 0
	00>   GPS_SAT_INFO: curr: 0 -> new: 1
	00>   COM_FLTMODE1: curr: -1 -> new: 8
	00>   COM_FLTMODE4: curr: -1 -> new: 1
	00>   COM_FLTMODE6: curr: -1 -> new: 7
	00>   COM_OF_NOEST: curr: 0 -> new: 1
	00>   RC1_MAX: curr: 2000.0000 -> new: 2007.0000
	00>   RC1_MIN: curr: 1000.0000 -> new: 1015.0000
	00>   RC1_TRIM: curr: 1500.0000 -> new: 1510.0000
	00>   RC2_MAX: curr: 2000.0000 -> new: 2013.0000
	00>   RC2_MIN: curr: 1000.0000 -> new: 1012.0000
	00>   RC2_TRIM: curr: 1500.0000 -> new: 1505.0000
	00>   RC3_MAX: curr: 2000.0000 -> new: 2013.0000
	00>   RC3_MIN: curr: 1000.0000 -> new: 1025.0000
	00>   RC3_TRIM: curr: 1500.0000 -> new: 1025.0000
	00>   RC4_MAX: curr: 2000.0000 -> new: 2013.0000
	00>   RC4_MIN: curr: 1000.0000 -> new: 1012.0000
	00>   RC4_TRIM: curr: 1500.0000 -> new: 1497.0000
	00>   RC5_MAX: curr: 2000.0000 -> new: 2014.0000
	00>   RC5_MIN: curr: 1000.0000 -> new: 1012.0000
	00>   RC5_TRIM: curr: 1500.0000 -> new: 1513.0000
	00>   RC6_MAX: curr: 2000.0000 -> new: 2014.0000
	00>   RC6_MIN: curr: 1000.0000 -> new: 1012.0000
	00>   RC6_TRIM: curr: 1500.0000 -> new: 1513.0000
	00>   RC7_MAX: curr: 2000.0000 -> new: 2014.0000
	00>   RC7_MIN: curr: 1000.0000 -> new: 1012.0000
	00>   RC7_TRIM: curr: 1500.0000 -> new: 1513.0000
	00>   RC8_MAX: curr: 2000.0000 -> new: 2014.0000
	00>   RC8_MIN: curr: 1000.0000 -> new: 1012.0000
	00>   RC8_TRIM: curr: 1500.0000 -> new: 1513.0000
	00>   RC_INPUT_PROTO: curr: -1 -> new: 2
	00>   RC_CHAN_CNT: curr: 0 -> new: 18
	00>   RC_MAP_ROLL: curr: 0 -> new: 1
	00>   RC_MAP_PITCH: curr: 0 -> new: 2
	00>   RC_MAP_THROTTLE: curr: 0 -> new: 3
	00>   RC_MAP_YAW: curr: 0 -> new: 4
	00>   RC_MAP_FLTMODE: curr: 0 -> new: 5
	00>   RC_MAP_RETURN_SW: curr: 0 -> new: 6
	00>   RC_MAP_ARM_SW: curr: 0 -> new: 7
	00>   RC_MAP_KILL_SW: curr: 0 -> new: 8
	00>   COM_RC_IN_MODE: curr: 3 -> new: 2
	00>   SENS_BOARD_ROT: curr: 0 -> new: 4
	00>   SENS_BOARD_X_OFF: curr: 0.0000 -> new: 0.4890
	00>   SENS_BOARD_Y_OFF: curr: 0.0000 -> new: 0.9470
	00>   CAL_ACC0_ID: curr: 0 -> new: 3408130
	00>   CAL_ACC0_PRIO: curr: -1 -> new: 50
	00>   CAL_ACC0_XOFF: curr: 0.0000 -> new: -0.1215
	00>   CAL_ACC0_YOFF: curr: 0.0000 -> new: 0.0307
	00>   CAL_ACC0_ZOFF: curr: 0.0000 -> new: -0.0272
	00>   CAL_ACC1_ID: curr: 0 -> new: 3408386
	00>   CAL_ACC1_PRIO: curr: -1 -> new: 50
	00>   CAL_ACC1_XOFF: curr: 0.0000 -> new: -0.0564
	00>   CAL_ACC1_YOFF: curr: 0.0000 -> new: 0.0629
	00>   CAL_ACC1_ZOFF: curr: 0.0000 -> new: 0.0129
	00>   CAL_ACC2_ID: curr: 0 -> new: 3408642
	00>   CAL_ACC2_PRIO: curr: -1 -> new: 50
	00>   CAL_ACC2_XOFF: curr: 0.0000 -> new: -0.0748
	00>   CAL_ACC2_YOFF: curr: 0.0000 -> new: 0.0465
	00>   CAL_ACC2_ZOFF: curr: 0.0000 -> new: -0.0505
	00>   CAL_GYRO0_ID: curr: 0 -> new: 3408130
	00>   CAL_GYRO0_PRIO: curr: -1 -> new: 50
	00>   CAL_GYRO0_XOFF: curr: 0.0000 -> new: 0.0004
	00>   CAL_GYRO0_YOFF: curr: 0.0000 -> new: 0.0024
	00>   CAL_GYRO0_ZOFF: curr: 0.0000 -> new: -0.0005
	00>   CAL_GYRO1_ID: curr: 0 -> new: 3408386
	00>   CAL_GYRO1_PRIO: curr: -1 -> new: 50
	00>   CAL_GYRO1_XOFF: curr: 0.0000 -> new: -0.0015
	00>   CAL_GYRO1_YOFF: curr: 0.0000 -> new: 0.0037
	00>   CAL_GYRO1_ZOFF: curr: 0.0000 -> new: -0.0000
	00>   CAL_GYRO2_ID: curr: 0 -> new: 3408642
	00>   CAL_GYRO2_PRIO: curr: -1 -> new: 50
	00>   CAL_GYRO2_XOFF: curr: 0.0000 -> new: -0.0008
	00> 241
	```