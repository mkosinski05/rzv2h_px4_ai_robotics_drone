# px4_msgs aarch64 prebuilt (board-compatible)

This is the px4_msgs aarch64 merge-install subtree, extracted from the board's
working ROS install (the version that matches the board's runtime FastCDR).

**Why it exists:** the Renesas xbuild image builds px4_msgs against a FastCDR
whose CDR encoding is incompatible with the board's runtime FastCDR — the
freshly cross-built px4_msgs fails at load ( `undefined symbol:
eprosima::fastcdr::Cdr::serialize` against FastCDR 2.2.5) or at deserialize
( `BadParamException: This member is not been selected` against 2.2.7). Only
px4_msgs is affected (it exercises FastCDR APIs the other msg packages don't).

`tools/build_app.sh ros-board` auto-passes this dir as `--px4-prebuilt` (unless
RZV_PX4_PREBUILT is set), so `cross_build_ros.sh` SKIPS building px4_msgs and
stages this board-compatible copy instead. deploy-ros then ships a px4_msgs that
actually runs on the board.

**Refresh policy:** re-extract from a known-good board install if the board's
ROS/FastCDR is upgraded:
  ssh root@<board> 'cd /home/root/ros2_ws/install && tar czf /tmp/p.tgz \
    lib/libpx4_msgs__*.so* share/px4_msgs include/px4_msgs \
    lib/python3.12/site-packages/px4_msgs' ...
