#!/usr/bin/env python3
"""
Gazebo Demo Motion with Balance Controller
Robot wheel-legged cần active balance controller để không bị ngã

Script này implement basic balance controller:
1. Đọc dữ liệu IMU (pitch angle, pitch rate)
2. Tính toán torque cần thiết để cân bằng
3. Gửi lệnh vận tốc bánh xe

Thuật toán tương tự như ControlTask.cpp:
    _balanceTorque = -(K1 * pitchRad + K2 * pitchRateRad + K4 * speed)
"""

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import Imu
from builtin_interfaces.msg import Duration
import math
import time


class BalancedGazeboDemo(Node):
    """Node điều khiển robot với balance controller"""
    
    # Tên các joint (phải khớp với URDF)
    LEG_JOINTS = [
        'left_front_joint_link',
        'left_l1_joint_link',
        'left_back_joint_link',
        'left_l4_joint_link',
        'right_front_joint_link',
        'right_l1_joint_link',
        'right_back_joint_link',
        'right_l4_joint_link',
    ]
    
    # === BALANCE CONTROLLER GAINS ===
    # Tuned for Gazebo simulation
    K1 = 15.0   # Pitch angle gain (proportional)
    K2 = 1.5    # Pitch rate gain (derivative/damping)
    K4 = 0.0    # Speed feedback gain (disabled for now)
    
    # Limits
    MAX_WHEEL_VEL = 10.0  # rad/s
    
    def __init__(self):
        super().__init__('balanced_gazebo_demo')
        
        # === State variables ===
        self.pitch = 0.0          # Current pitch angle (rad)
        self.pitch_rate = 0.0     # Current pitch rate (rad/s)
        self.current_speed = 0.0  # Current forward speed
        self.imu_received = False
        
        # === Publishers ===
        self.leg_pub = self.create_publisher(
            JointTrajectory,
            '/leg_joint_position_controller/joint_trajectory',
            10
        )
        
        self.wheel_pub = self.create_publisher(
            Float64MultiArray,
            '/wheel_velocity_controller/commands',
            10
        )
        
        # === Subscriber for IMU ===
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu/data',
            self.imu_callback,
            10
        )
        
        # === Control loop at 50Hz ===
        self.control_timer = self.create_timer(0.02, self.control_loop)
        
        self.start_time = time.time()
        
        self.get_logger().info('=' * 60)
        self.get_logger().info('Balanced Gazebo Demo - WITH BALANCE CONTROLLER')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'Balance gains: K1={self.K1}, K2={self.K2}')
        self.get_logger().info('Waiting for IMU data on /imu/data...')
        self.get_logger().info('')
        self.get_logger().info('Press Ctrl+C to stop')
        self.get_logger().info('=' * 60)

    def imu_callback(self, msg: Imu):
        """Extract pitch angle and rate from IMU quaternion"""
        # Get quaternion
        q = msg.orientation
        
        # Convert quaternion to pitch angle (rotation around Y-axis)
        # Using simplified conversion for pitch
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        if abs(sinp) >= 1:
            self.pitch = math.copysign(math.pi / 2, sinp)
        else:
            self.pitch = math.asin(sinp)
        
        # Get pitch rate from gyroscope (angular velocity around Y-axis)
        self.pitch_rate = msg.angular_velocity.y
        
        if not self.imu_received:
            self.imu_received = True
            self.get_logger().info(f'IMU data received! Initial pitch: {math.degrees(self.pitch):.2f}°')

    def control_loop(self):
        """Main control loop - balance controller"""
        if not self.imu_received:
            # Still waiting for IMU
            return
        
        current_time = time.time() - self.start_time
        
        # === BALANCE CONTROLLER ===
        # State-feedback control: torque = -(K1*pitch + K2*pitch_rate + K4*speed)
        # Converting torque to wheel velocity (simplified)
        balance_vel = -(self.K1 * self.pitch + self.K2 * self.pitch_rate)
        
        # Clamp to limits
        balance_vel = max(-self.MAX_WHEEL_VEL, min(self.MAX_WHEEL_VEL, balance_vel))
        
        # Send to wheels (both wheels same velocity for balance)
        self.send_wheel_velocities(balance_vel, balance_vel)
        
        # Log every second
        if int(current_time) != int(current_time - 0.02):
            self.get_logger().info(
                f'Pitch: {math.degrees(self.pitch):+6.2f}° | '
                f'Rate: {math.degrees(self.pitch_rate):+6.1f}°/s | '
                f'Wheel: {balance_vel:+5.2f} rad/s'
            )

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
        """Gửi lệnh vận tốc cho bánh xe"""
        msg = Float64MultiArray()
        msg.data = [float(left_vel), float(right_vel)]
        self.wheel_pub.publish(msg)

    def stop_robot(self):
        """Dừng robot"""
        self.send_wheel_velocities(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = BalancedGazeboDemo()
    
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
