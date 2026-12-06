## Camera Capture Debug
- ROS2 Debug
	```
	source /opt/ros/jazzy/setup.bash
	source /home/root/ros2_ws/install/setup.bash
	
	ros2 topic hz /active_track/detections
	ros2 topic echo --once /active_track/detections
	```
- [[Camera Pipeline#Check the camera format and startup logs]]
- 