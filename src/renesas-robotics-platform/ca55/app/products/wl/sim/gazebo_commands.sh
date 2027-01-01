#!/bin/bash
# ============================================
# Các lệnh ROS 2 để điều khiển robot trong Gazebo
# ============================================
# 
# CÁCH SỬ DỤNG:
# 1. Chạy Gazebo trước: ./simulation/run_gazebo.sh
# 2. Mở terminal mới và chạy từng lệnh bên dưới
#
# ============================================

# Source environment (chạy trước mọi lệnh)
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash

echo "============================================"
echo " Hướng dẫn Điều khiển Robot trong Gazebo"
echo "============================================"
echo ""
echo "1. CÁC LỆNH KIỂM TRA"
echo "   ros2 control list_controllers"
echo "   ros2 topic echo /joint_states"
echo ""
echo "2. ĐỨNG VỮNG (copy và paste)"
echo "   Xem bên dưới..."
echo ""
echo "3. CHẠY DEMO SCRIPT"
echo "   python3 simulation/demo_gazebo_motion.py"
echo "============================================"

# ============================================
# LỆNH 1: ROBOT ĐỨNG VỮNG
# ============================================
# Copy và paste lệnh này để robot đứng vững:

cat << 'STAND_CMD'

# === LỆNH ĐỂ ROBOT ĐỨNG VỮNG ===
ros2 topic pub --once /leg_joint_position_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory "{
    joint_names: [
      'left_front_joint_link',
      'left_l1_joint_link',
      'left_back_joint_link',
      'left_l4_joint_link',
      'right_front_joint_link',
      'right_l1_joint_link',
      'right_back_joint_link',
      'right_l4_joint_link'
    ],
    points: [{
      positions: [0.0, -0.5, 0.0, 0.5, 0.0, 0.5, 0.0, -0.5],
      time_from_start: {sec: 2, nanosec: 0}
    }]
  }"

STAND_CMD

# ============================================
# LỆNH 2: NGỒI THẤP (CROUCH)
# ============================================

cat << 'CROUCH_CMD'

# === LỆNH ĐỂ ROBOT NGỒI THẤP ===
ros2 topic pub --once /leg_joint_position_controller/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory "{
    joint_names: [
      'left_front_joint_link',
      'left_l1_joint_link',
      'left_back_joint_link',
      'left_l4_joint_link',
      'right_front_joint_link',
      'right_l1_joint_link',
      'right_back_joint_link',
      'right_l4_joint_link'
    ],
    points: [{
      positions: [0.0, -1.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0],
      time_from_start: {sec: 2, nanosec: 0}
    }]
  }"

CROUCH_CMD

# ============================================
# LỆNH 3: TIẾN VỀ PHÍA TRƯỚC
# ============================================

cat << 'FORWARD_CMD'

# === LỆNH ĐỂ ROBOT TIẾN THẲNG ===
# Gửi liên tục (Ctrl+C để dừng)
ros2 topic pub /wheel_velocity_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [3.0, 3.0]}"

FORWARD_CMD

# ============================================
# LỆNH 4: LÙI VỀ PHÍA SAU
# ============================================

cat << 'BACKWARD_CMD'

# === LỆNH ĐỂ ROBOT LÙI ===
ros2 topic pub /wheel_velocity_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [-3.0, -3.0]}"

BACKWARD_CMD

# ============================================
# LỆNH 5: QUAY TRÁI
# ============================================

cat << 'TURN_LEFT_CMD'

# === LỆNH ĐỂ ROBOT QUAY TRÁI ===
ros2 topic pub /wheel_velocity_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [-2.0, 2.0]}"

TURN_LEFT_CMD

# ============================================
# LỆNH 6: QUAY PHẢI
# ============================================

cat << 'TURN_RIGHT_CMD'

# === LỆNH ĐỂ ROBOT QUAY PHẢI ===
ros2 topic pub /wheel_velocity_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [2.0, -2.0]}"

TURN_RIGHT_CMD

# ============================================
# LỆNH 7: DỪNG BÁNH XE
# ============================================

cat << 'STOP_CMD'

# === LỆNH ĐỂ DỪNG BÁNH XE ===
ros2 topic pub --once /wheel_velocity_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0]}"

STOP_CMD

echo ""
echo "============================================"
echo " Để chạy demo tự động, dùng lệnh:"
echo " python3 simulation/demo_gazebo_motion.py"
echo "============================================"
