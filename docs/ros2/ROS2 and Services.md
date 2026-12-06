## ROS2  Setup
The Drone runs the following to start ROS2. To test the ROS2 in terminal run the following.
```bash
source /opt/ros/jazzy/setup.bash && \
source /home/root/ros2_ws/install/setup.bash 
```
## ROS2 Topics and nodes
```bash
root@ubuntu:~# ros2 topic list

/active_track/detections
/active_track/locked_track_id
/active_track/target
/active_track/tracks
/fmu/in/offboard_control_mode
/fmu/in/trajectory_setpoint
/fmu/in/vehicle_command
/fmu/out/vehicle_attitude
/fmu/out/vehicle_local_position
/fmu/out/vehicle_status
/gesture_controller/state
/parameter_events
/perception/gestures
/rosout

root@ubuntu:~# ros2 node list

/active_track_selector
/active_track_tracker
/detection_bridge
/gesture_classifier
/gesture_controller
/px4_follower
/px4_follower_supervisor
/qgc_track_bridge
/rec_trigger

```




```bash
ros2 launch rzv2h_bringup_drone gesture.launch.py
```

Breakdown:

- `ros2` — the ROS 2 command-line tool.
- `launch` — tells ROS 2 to run a launch description.
- `rzv2h_bringup_drone` — the ROS package containing the launch file.
- `gesture.launch.py` — the launch file to run.

The source file is `gesture.launch.py`. The package installs its `launch/` directory into the ROS workspace, as specified in `CMakeLists.txt`. On the board, the installed copy is typically under:

```text
/home/root/ros2_ws/install/share/rzv2h_bringup_drone/launch/gesture.launch.py
```

To locate it in the sourced ROS environment, run:

```bash
ros2 pkg prefix rzv2h_bringup_drone
```

The launch file also accepts options such as `classifier:=true`, `bridge:=true`, and `pose_source:=shm`. The `ros2-gesture.service` uses:

```bash
ros2 launch rzv2h_bringup_drone gesture.launch.py \
  classifier:=true bridge:=false pose_source:=shm
```

That starts the controller and classifier, skips the bridge nodes, and configures the classifier to use shared-memory pose input.