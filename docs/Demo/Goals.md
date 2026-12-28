Demos 1 and 2 can run on what you have now. **Demo 3 can't run with the current hand-gesture controller**, because it has no way to hold height. Details are below.

## What each ROS 2 controller can do

| | `hand_attitude_controller` | `gesture_controller` |
|---|---|---|
| PX4 interface | OFFBOARD attitude + fixed thrust | OFFBOARD velocity (`TrajectorySetpoint`) |
| Input | Hand tilt gives roll. Open palm engages. Fist holds at 0 thrust. | Body-pose gestures: arm raised/lowered climbs/descends, arms extended yaws, arms forward/back moves |
| Altitude control | None. Thrust is open-loop (`thrust.cmd`) | PX4 holds height from the EKF |
| Safe to hover? | **No** | Possibly, with caveats below |

The thumbs up/down throttle gestures in `HAND_GESTURE_PX4_INTEGRATION_GUIDE.md` are not implemented. My grep of the controller source found only fist handling, and the demo guide describes roll only. Pitch isn't mapped either.

## Demo 1 and 2 (props off)

These share one stack. Follow [hand-attitude-offboard-demo.md](docs/hand-attitude-offboard-demo.md).

1. **Params in `config.txt`**, since it overrides QGC:
   - `COM_FORCE_OF_ARM 1`
   - `COM_OF_NOEST 1`
   - `SYS_HAS_BARO 0`, which removes the baro arming requirement you asked about
   - `EKF2_MAG_TYPE 5` for indoor use ([SD_CONFIG.md](docs/SD_CONFIG.md)), because an indoor mag is disturbed and drags yaw
2. **Services:** enable `custom_xrce_agent`, `qgc_track_bridge`, `hand_attitude_preflight` and `hand_attitude`. Disable `active-track`.
3. **Cold power-cycle** the board. A warm reboot does not reload the CR8 firmware.
4. **Demo 1, PX4 responds to the CA55:**
   - Run `ros2 topic list | grep /fmu`. The log shows the XRCE client already syncing with the agent.
   - Echo `/fmu/out/vehicle_status` and `vehicle_attitude` to confirm PX4 data reaches ROS.
   - Run `bash /home/root/demo_hand_live.sh 0.10`. In QGC, confirm the mode changes to Offboard when you arm, with the RC flight-mode switch set to Offboard.
   - Check that `actuator_motors` or the PWM outputs move. I haven't confirmed that topic is bridged, so check `dds_topics.yaml`.
5. **Demo 2, hand tilt:** lock a hand, RC-arm into Offboard, tilt the hand, and watch the motor outputs differ left and right. In the current hand controller, hand-only `HAND_FIST` requests ARM only when started with `--gesture-arm`; it does not disarm. Ctrl-C sends DISARM.

**Safety:** props off and the RC kill switch in hand.

## Demo 3 (hover at 3–4 ft)

**What already helps:** the board defaults already use the downward lidar for height (`EKF2_HGT_REF 2`, `EKF2_RNG_CTRL 2`, `EKF2_BARO_CTRL 0`). Height of about 1 to 1.2 m is well inside the TFmini's range.

**Blockers and risks:**
1. **Wrong controller for hand gestures.** To hover, use `gesture_controller` (velocity mode, PX4 holds height). It reacts to arm poses, not hand gestures. A hand-gesture hover needs a new or modified node, for example hand tilt to lateral velocity and open/closed palm for climb/hold. I can write that.
2. **No horizontal position indoors.** I could not verify what PX4's position controller does in OFFBOARD velocity mode with `COM_OF_NOEST=1` and no GPS or optical-flow XY estimate. The drone may drift or fail over to descent. Test this tethered before any free hover.
3. **PID is untuned.** Do not hover untuned. Tune rate and attitude loops first. `mc_autotune_attitude_control` is built in, but it needs flight. Use a tether or a net and low thrust.
4. **The bench failsafe is wrong for flight.** `COM_OBL_RC_ACT 7` disarms on OFFBOARD loss. That is right on the bench and drops the drone from 1 m. Change it to Land or Hold for demo 3. I haven't checked the value numbers, so read them from the QGC param description. `hand_attitude`'s preflight expects 7, but only that demo uses it.
5. **Saved params.** Param save was failing in your last log (`errno=9`). Confirm your calibrations survive a power-cycle before relying on them.

## Suggested order for Demo 3
1. **Tethered Altitude mode via RC:** this checks lidar height hold and basic stability. Tune with autotune here.
2. **`gesture_controller` with `dry_run: true`:** use the `SetGestureMode` service in `gesture.launch.py`. It publishes heartbeat only, with zero velocities, so you can see PX4 accept OFFBOARD.
3. **Live gestures, tethered, low:** then free hover once XY behaviour is understood.

Do you want a hand-gesture hover node, or to use the existing arm-pose `gesture_controller` for Demo 3? I'd go with the existing node first to cut risk. I can also draft the `config.txt` changes for the bench and flight cases.

# Next Steps: Demo Plan on the Two Focus Services

The two demos use only these CA55 services:

| Service | Role in the demo |
|---|---|
| `custom_xrce_agent.service` | Video stream to QGC, and the ROS 2 ↔ CR8 (PX4) link over OpenAMP/XRCE. Also serves the UDP control port `50020`. |
| `ros2-gesture.service` | Hand-gesture pipeline: classifier plus `gesture_controller`. Runs `gesture.launch.py classifier:=true bridge:=false pose_source:=shm`. |

`ros2-gesture.service` is `BindsTo` the agent, so restarting the agent also restarts the gesture pipeline. It needs the drop-in `board/ca55/systemd/custom_xrce_agent.service.d/ros2-gesture-shm.conf` installed, or its `ExecStartPre` guard aborts startup.

Work in this order. Each step is the exit gate for the next.

## Step 1: Ready on the bench (props off)

1. **Cold power-cycle** the board. A warm reboot does not reload the CR8 firmware.
2. **Config in `config.txt`:** `SYS_HAS_BARO 0`, `COM_FORCE_OF_ARM 1`, `COM_OF_NOEST 1`, `COM_OBL_RC_ACT 7`, `COM_OF_LOSS_T 0.5`, `COM_FLTMODE6 7`. Keep the `EKF2_MAG_TYPE 5` indoor setting from [SD_CONFIG.md](../SD_CONFIG.md) in mind.
3. **Fix QGC status:** the warnings were "Barometer 0 missing", "No valid position estimate", and "No manual control input". Use Stabilized, not Hold or Position, because indoors there is no XY estimate. Check `COM_RC_IN_MODE` and `SYS_HAS_BARO` in the QGC parameter panel.
4. **Confirm saved params persist.** The last log had `param save` failing with `errno=9`. Fix that before relying on any tuning.

**Exit gate:** QGC reads Ready in Stabilized, with no baro or position errors.

## Step 2: Demo A, CR8 communication and video (`custom_xrce_agent`)

1. Check the agent: `systemctl status custom_xrce_agent`, and confirm the journal shows the XRCE client synced with the CR8.
2. Confirm PX4 data reaches ROS: `ros2 topic list | grep /fmu`, then `ros2 topic hz /fmu/out/vehicle_status`.
3. Enable the view mode over UDP. Use the hand-mode command from the appendix, which sets `view_mode: "hand"`.
4. Confirm the video in QGC and the inference timings in the agent telemetry. The earlier board test returned `infer_hand_ms=66.6` for hand mode.

**Exit gate:** QGC shows the live video with the hand overlay, and `/fmu/out/*` topics update at their normal rate.

**Check before you run this:** the appendix command sends `demo_mode: "active_track"`. In [demo-arbiter.sh](../../board/ca55/systemd/demo-arbiter.sh), that mode starts `px4-follower`, which publishes setpoints. That would compete with the gesture controller. Run `systemctl status px4-follower active-track` and confirm both are inactive. If the arbiter starts them, the hand-gesture demo must use a `demo_mode` that does not start them.

## Step 3: Demo B, hand gesture (`ros2-gesture.service`)

1. Start the pipeline: `systemctl start ros2-gesture`, then `journalctl -u ros2-gesture -f`.
2. Watch the observations: echo the gesture topic (the controller logs `/perception/gestures`; verify the exact name with `ros2 topic list`).
3. Enable the controller in **dry run** first, so it only sends heartbeat with zero velocities:
   ```bash
   ros2 service call /gesture_controller/set_mode drone_gesture_msgs/srv/SetGestureMode \
     "{enable: true, max_vx_mps: 1.0, max_vy_mps: 1.0, max_vz_mps: 0.5, max_yaw_rate_rps: 0.5, dry_run: true}"
   ```
4. Put PX4 in Offboard. Confirm it accepts the heartbeat.
5. Turn off dry run only once steps 1 to 4 are clean. Keep props off. Each gesture should produce the expected velocity in `/fmu/in/trajectory_setpoint`.

**Exit gate:** each recognised gesture produces the expected setpoint in the log, PX4 accepts OFFBOARD, and stopping the node or the agent drops the setpoint stream.

**Limit to know now:** `gesture_controller` maps body-pose observations (arm raised, arm lowered, arm extended, forward/back). It does not map hand shapes. The classifier's `thumbs_up` is not wired to a flight command, and there is no thumbs-down. Thumbs-up hover, thumbs-down land, and spin are a new feature, listed below.

## Step 4: Hand-gesture hover, land, and spin (new work)

Nothing in this step exists yet.

1. **Classifier:** split `thumbs_up` from `thumbs_down` by the thumb tip relative to its MCP (landmark 4 vs 2). Require a debounce and a confidence margin. Publish them as `OBS_CUSTOM` with labels.
2. **Gesture map:** in `gesture_controller`, map thumbs-up to climb to about 1 m then hold, thumbs-down to land, and an optional open-palm to a slow 360° yaw.
3. **Safety:** no hand or an unrecognised hand holds height. A hand lost beyond N seconds triggers a land. Set a height ceiling.
4. **Blocker:** holding XY without GPS or optical flow is not verified. Confirm whether the drone has an optical-flow sensor. If it doesn't, the first hover is tethered, 0.3–0.5 m, and supervised.

## Step 5: Before any free flight

1. **PID:** run `mc_autotune_attitude_control` tethered, then tune by hand if needed.
2. **Failsafe:** change `COM_OBL_RC_ACT` from Disarm to Land or Hold for anything beyond a bench test. Check the value in the QGC param description.
3. **Cleanup:** remove `? sleep 2` in `rcS` and the `[RTT][BNO055]` trace in the startup shim now that the BNO055 is confirmed.

## What I need from you

1. The QGC values of `SYS_HAS_BARO` and `COM_RC_IN_MODE`.
2. Whether `px4-follower` and `active-track` are inactive when you run the hand-mode UDP command.
3. Whether the drone has an optical-flow sensor.

I have not changed any code or params for this plan.


# Appendix
## Check CA55 Services

[[ROS2 Gesture Service]]
[[CA55 custom_xrce_agent trace]]

## ROS2 Demos
Not supported [[hand-attitude-offboard-demo]] 
[[HAND_GESTURE_PX4_INTEGRATION_GUIDE]]
[[Person and Hand Demo Test]]
## Running Custom ROS2 Modes

The RZV2H ROS2 has two custom modes. To start the modes run the following 

- Person mode:
  ```bash
  python3 -c 'import socket,json; socket.socket(socket.AF_INET,socket.SOCK_DGRAM).sendto(json.dumps({"demo_mode":"active_track","view_mode":"person","conf_min":0.50,"draw_skeleton":True}).encode(),("127.0.0.1",50020))'
  ```
- Hand mode:
  ```bash
  python3 -c 'import socket,json; socket.socket(socket.AF_INET,socket.SOCK_DGRAM).sendto(json.dumps({"demo_mode":"active_track","view_mode":"hand","conf_min":0.15,"draw_skeleton":True}).encode(),("127.0.0.1",50020))'
  ```

The board-side UDP interface was tested and returned:

- Person: `infer_pose_ms=72.6`, `infer_hand_ms=0`
- Hand: `infer_pose_ms=0`, `infer_hand_ms=66.6`

Stock QGC remains responsible for video display and PX4 MAVLink modes only. I also added a stock-QGC limitation to `hand-attitude-offboard-demo.md`.
