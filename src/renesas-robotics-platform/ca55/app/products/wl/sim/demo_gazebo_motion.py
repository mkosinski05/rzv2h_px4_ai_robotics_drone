#!/usr/bin/env python3
"""
Gazebo Demo Motion Script for Wheel-Legged Robot
Controls robot using ros2_control joint trajectory and velocity controllers

CHÚ Ý QUAN TRỌNG:
- Robot wheel-legged này CẦN thuật toán tự cân bằng để di chuyển
- Script này KHÔNG có balance controller, chỉ điều khiển trực tiếp joints
- Để di chuyển an toàn, cần chạy node điều khiển wl_base_node với mock mode

Demo này chỉ thực hiện các động tác AN TOÀN:
1. Nhún nhảy tại chỗ (bobbing)
2. Quay bánh xe tại chỗ (wheels spin) - không làm robot di chuyển
"""

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Float64MultiArray
from builtin_interfaces.msg import Duration
import math
import time


class GazeboDemoMotion(Node):
    """Node điều khiển robot trong Gazebo simulation"""
    
    # Tên các joint (phải khớp với URDF)
    LEG_JOINTS = [
        'left_front_joint_link',   # Motor trước trái
        'left_l1_joint_link',      # Thanh chân trái phía trước
        'left_back_joint_link',    # Motor sau trái
        'left_l4_joint_link',      # Thanh chân trái phía sau
        'right_front_joint_link',  # Motor trước phải
        'right_l1_joint_link',     # Thanh chân phải phía trước
        'right_back_joint_link',   # Motor sau phải
        'right_l4_joint_link',     # Thanh chân phải phía sau
    ]
    
    # Góc đứng (radians) - giữ nguyên vị trí spawn mặc định
    STAND_POSITIONS = [0.0] * 8  # Tất cả = 0

    def __init__(self):
        super().__init__('gazebo_demo_motion')
        
        # Publisher cho leg position controller
        self.leg_pub = self.create_publisher(
            JointTrajectory,
            '/leg_joint_position_controller/joint_trajectory',
            10
        )
        
        # Publisher cho wheel velocity controller
        self.wheel_pub = self.create_publisher(
            Float64MultiArray,
            '/wheel_velocity_controller/commands',
            10
        )
        
        # Timer 10Hz
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        self.start_time = time.time()
        self.current_phase = 0
        
        self.get_logger().info('=' * 60)
        self.get_logger().info('Gazebo Demo Motion - CHẾ ĐỘ AN TOÀN')
        self.get_logger().info('=' * 60)
        self.get_logger().info('Sequence:')
        self.get_logger().info('  1. Nhún nhảy tại chỗ (0-15s) - bobbing')
        self.get_logger().info('  2. Quay bánh xe tại chỗ (15-25s) - wheels spin')
        self.get_logger().info('  3. Nghỉ (25-30s)')
        self.get_logger().info('')
        self.get_logger().info('⚠️  Robot KHÔNG di chuyển vì thiếu balance controller')
        self.get_logger().info('⚠️  Để di chuyển, chạy wl_base_node với mock_mode:=true')
        self.get_logger().info('=' * 60)

    def send_leg_positions(self, positions, duration_sec=1.0):
        """Gửi lệnh vị trí cho các khớp chân"""
        msg = JointTrajectory()
        msg.joint_names = self.LEG_JOINTS
        
        point = JointTrajectoryPoint()
        point.positions = [float(p) for p in positions]
        point.time_from_start = Duration(sec=int(duration_sec), nanosec=int((duration_sec % 1) * 1e9))
        
        msg.points = [point]
        self.leg_pub.publish(msg)

    def send_wheel_velocities(self, left_vel, right_vel):
        """Gửi lệnh vận tốc cho bánh xe [left, right]"""
        msg = Float64MultiArray()
        msg.data = [float(left_vel), float(right_vel)]
        self.wheel_pub.publish(msg)

    def timer_callback(self):
        current_time = time.time() - self.start_time
        
        # Cycle duration: 30 seconds
        cycle_time = current_time % 30.0
        
        if cycle_time < 15.0:
            # Phase 1: Nhún nhảy tại chỗ (bobbing)
            phase_progress = cycle_time
            
            if self.current_phase != 1:
                self.current_phase = 1
                self.get_logger().info('Phase 1: Nhún nhảy tại chỗ...')
            
            # Nhún nhảy: thay đổi TẤT CẢ khớp đối xứng
            # Sử dụng sin để tạo chuyển động mượt
            amplitude = 0.1  # rad (khoảng 5.7 độ) - giảm biên độ
            offset = amplitude * math.sin(phase_progress * 1.5)  # Chậm hơn
            
            # Cấu trúc: front_motor, l1, back_motor, l4 cho mỗi bên
            # Để cân bằng: tất cả các khớp phải thay đổi cùng lúc
            positions = [
                offset,     # left_front_motor - nghiêng nhẹ
                -offset,    # left_l1 - nhún
                offset,     # left_back_motor - nghiêng nhẹ (cùng chiều front)
                offset,     # left_l4 - đối xứng với l1
                offset,     # right_front_motor - nghiêng nhẹ (cùng chiều left)
                offset,     # right_l1 - đối xứng với left_l1
                offset,     # right_back_motor - nghiêng nhẹ
                -offset,    # right_l4 - đối xứng
            ]
            
            self.send_leg_positions(positions, duration_sec=0.2)
            self.send_wheel_velocities(0.0, 0.0)  # Dừng bánh xe
            
        elif cycle_time < 25.0:
            # Phase 2: Giữ yên và demo quay bánh xe TẠI CHỖ (rất chậm)
            phase_progress = cycle_time - 15.0
            
            if self.current_phase != 2:
                self.current_phase = 2
                self.get_logger().info('Phase 2: Demo quay bánh xe (rất chậm)...')
                self.send_leg_positions(self.STAND_POSITIONS, duration_sec=0.5)
            
            # Chỉ quay bánh xe RẤT CHẬM và CÙNG CHIỀU để không tạo moment xoay
            # Tốc độ thấp để không làm robot mất cân bằng
            slow_speed = 0.5 * math.sin(phase_progress * 0.3)  # Rất chậm
            self.send_wheel_velocities(slow_speed, slow_speed)  # Cùng chiều
            
        else:
            # Phase 3: Nghỉ
            if self.current_phase != 3:
                self.current_phase = 3
                self.get_logger().info('Phase 3: Nghỉ...')
                self.send_leg_positions(self.STAND_POSITIONS, duration_sec=0.5)
            
            self.send_wheel_velocities(0.0, 0.0)

    def stop_robot(self):
        """Dừng robot an toàn"""
        self.send_wheel_velocities(0.0, 0.0)
        self.send_leg_positions(self.STAND_POSITIONS, duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = GazeboDemoMotion()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Stopping robot...')
        node.stop_robot()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
