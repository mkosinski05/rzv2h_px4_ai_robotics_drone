#!/usr/bin/env python3
"""
HIL Joint State Bridge for RViz Visualization

This script:
1. Listens for HIL feedback packets from Gazebo/custom_agent
2. Decodes motor positions from CAN frames  
3. Publishes /joint_states for RViz visualization

HIL Packet Format (from HilIgnitionPlugin):
- Header: 0x48494C42 ("HILB")
- Type: 0 = TX (cmd), 1 = RX (feedback)
- CanFrame: {id, data[8], dlc, isExtended}

Motor Feedback CAN Format (type=1):
- CAN ID: (cmdId << 24) | (nodeId << 16) | hostId
- data[0-1]: position (16-bit)
- data[2]: velocity high (4-bit)
- data[3]: velocity low (4-bit) | kp high (4-bit)
- (etc.)

Joint Names (matching URDF):
- Motor 1: left_front_joint_link
- Motor 2: left_back_joint_link  
- Motor 3: right_front_joint_link
- Motor 4: right_back_joint_link
- Motor 5: left_wheel_joint_link
- Motor 6: right_wheel_joint_link
"""

import socket
import struct
import threading
import argparse
import os
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import TransformStamped, PoseStamped, Point, Twist
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker
from std_srvs.srv import Empty, SetBool
import tf2_ros
import math


class HilJointStateBridge(Node):
    """Bridge between HIL UDP feedback and ROS2 /joint_states topic."""
    
    # CyberGear constants (TURNS, not radians)
    P_MIN = -16.0
    P_MAX = 16.0
    V_MIN = -50.0
    V_MAX = 50.0
    REDUCTION_RATIO = 8.0  # Motor gear reduction

    # Robot physical parameters (from RobotTypes.h)
    WHEEL_RADIUS = 0.085    # meters
    WHEELBASE = 0.4118      # meters (track width between left/right wheels)
    
    # Joint names matching URDF
    JOINT_NAMES = [
        "left_front_joint_link",   # Motor 1
        "left_back_joint_link",    # Motor 2
        "right_front_joint_link",  # Motor 3
        "right_back_joint_link",   # Motor 4
        "left_wheel_joint_link",   # Motor 5
        "right_wheel_joint_link",  # Motor 6
    ]
    
    # Link joints that depend on motor joints (for 5-bar linkage approximation)
    # These are passive joints that we'll compute based on motor positions
    LINK_JOINTS = [
        "left_l1_joint_link",   # Depends on left_front (Hip - Rigid)
        "left_l3_joint_link",   # Back Knee - Determined by FK
        "left_l4_joint_link",   # Depends on left_back (Hip - Rigid)
        "right_l1_joint_link",  # Depends on right_front (Hip - Rigid)
        "right_l3_joint_link",  # Back Knee - Determined by FK
        "right_l4_joint_link",  # Depends on right_back (Hip - Rigid)
    ]
    
    def __init__(self, board_ip, register_port, heartbeat_interval, listen_port):
        super().__init__('hil_joint_state_bridge')
        self.board_ip = board_ip
        self.register_port = register_port
        self.heartbeat_interval = heartbeat_interval
        self.listen_port = listen_port
        
        # Publisher for joint states
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        
        # TF Broadcaster for base_link orientation (from IMU)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        # IMU Subscription
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu/data',
            self.imu_callback,
            10
        )
        self.latest_imu = None
        
        # Thread lock for motor data (prevents jitter from UDP/timer race condition)
        self.motor_lock = threading.Lock()

        # Store latest motor positions (in radians, at joint level)
        self.motor_positions = [0.0] * 6
        self.motor_velocities = [0.0] * 6
        # Direction for each motor (1.0 or -1.0)
        self.motor_directions = [1.0] * 6

        # Initial motor positions (captured at startup) - used as reference zero
        self.motor_initial_positions = [None] * 6
        self.initial_capture_complete = False

        # Static offset for each motor (radians) - NOT USED when using relative mode
        # self.motor_offsets = [math.pi, math.pi, math.pi, math.pi, 0.0, 0.0]

        # Wheel position integration (for velocity->position conversion)
        self.wheel_positions_integrated = [0.0, 0.0]  # Left, Right
        self.last_update_time = self.get_clock().now()

        # Debug counter for periodic logging
        self.publish_counter = 0

        # Odometry state
        self.odom_x = 0.0       # meters (global X position)
        self.odom_y = 0.0       # meters (global Y position)
        self.odom_theta = 0.0   # radians (global heading, from IMU)

        # Publishers for odometry and visualization
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.path_pub = self.create_publisher(Path, '/trajectory_path', 10)
        self.marker_pub = self.create_publisher(Marker, '/direction_arrow', 10)

        # AI obstacle packet counter (monitoring only — control runs on Board)
        self.obstacle_pkt_count = 0

        # Service for resetting odometry
        self.reset_odom_srv = self.create_service(
            Empty, '/reset_odometry', self.reset_odometry_callback)

        # Trajectory path history
        self.trajectory_path = Path()
        self.trajectory_path.header.frame_id = "map"
        self.path_downsample_counter = 0
        self.PATH_DOWNSAMPLE_RATE = 20  # Add pose every 20 cycles (0.2s at 100Hz)

        # UDP socket for receiving HIL commands (from Agent -> Gazebo)
        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.udp_sock.bind(('0.0.0.0', self.listen_port))
        self.udp_sock.settimeout(0.1)

        # UDP socket for heartbeat registration (host IP auto-learn on board)
        self.registration_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.registration_msg = b'HIL_BRIDGE_HEARTBEAT'
        self.registration_warn_interval = 5.0
        self.next_registration_warn_time = 0.0

        self.get_logger().info("HIL Joint State Bridge started")
        self.running = True
        self.shutdown_event = threading.Event()

        self.get_logger().info(f"Listening on UDP port {self.listen_port} (Visualizing Commands)")
        self.get_logger().info(
            f"Registration heartbeat -> {self.board_ip}:{self.register_port} "
            f"(every {self.heartbeat_interval:.1f}s)"
        )

        # Start UDP receive + registration heartbeat threads
        self.pkt_count = 0
        self.udp_thread = threading.Thread(target=self.udp_receive_loop, daemon=True)
        self.udp_thread.start()
        self.heartbeat_thread = threading.Thread(target=self.registration_heartbeat_loop, daemon=True)
        self.heartbeat_thread.start()
        
        # Timer to publish joint states at fixed rate
        self.create_timer(0.01, self.publish_joint_states)  # 100 Hz

    def imu_callback(self, msg):
        """Store the latest IMU message."""
        self.latest_imu = msg

    def reset_odometry_callback(self, request, response):
        """Reset odometry to origin (0, 0, 0)."""
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0
        self.trajectory_path.poses.clear()
        self.get_logger().info("✅ Odometry reset to origin (0, 0)")
        return response

    def quaternion_from_euler(self, roll, pitch, yaw):
        """Convert Euler angles (radians) to quaternion."""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q_w = cr * cp * cy + sr * sp * sy
        q_x = sr * cp * cy - cr * sp * sy
        q_y = cr * sp * cy + sr * cp * sy
        q_z = cr * cp * sy - sr * sp * cy

        return (q_x, q_y, q_z, q_w)

    def quaternion_to_yaw(self, q):
        """Extract yaw angle from quaternion."""
        # yaw (z-axis rotation)
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def compute_odometry(self, dt):
        """
        Compute robot odometry using differential drive kinematics + IMU fusion.

        Algorithm:
        1. Get wheel angular velocities (already in rad/s)
        2. Compute robot linear and angular velocities
        3. Use IMU orientation for accurate heading (reduces wheel slip error)
        4. Integrate velocities to update global position (x, y)

        Returns: (x, y, theta, v_linear, omega)
        """
        # Step 1: Get wheel angular velocities (rad/s at wheel level)
        v_left_wheel = self.motor_velocities[4]   # Left wheel (rad/s)
        v_right_wheel = self.motor_velocities[5]  # Right wheel (rad/s)

        # Step 2: Convert to linear velocities at wheel contact point
        v_left_linear = v_left_wheel * self.WHEEL_RADIUS   # m/s
        v_right_linear = v_right_wheel * self.WHEEL_RADIUS # m/s

        # Step 3: Differential drive forward kinematics
        v_robot = (v_left_linear + v_right_linear) / 2.0  # Forward velocity (m/s)
        omega_wheels = (v_right_linear - v_left_linear) / self.WHEELBASE  # rad/s (from wheels)

        # Step 4: Use IMU orientation for accurate heading (more robust than wheel integration)
        if self.latest_imu:
            # Extract yaw from IMU quaternion (reduces drift from wheel slip)
            self.odom_theta = self.quaternion_to_yaw(self.latest_imu.orientation)
        else:
            # Fallback: Integrate wheel-based angular velocity (less accurate)
            self.odom_theta += omega_wheels * dt

        # Step 5: Integrate position in global frame
        # Robot moves forward in its local X-axis, transform to global frame
        delta_x = v_robot * math.cos(self.odom_theta) * dt
        delta_y = v_robot * math.sin(self.odom_theta) * dt

        self.odom_x += delta_x
        self.odom_y += delta_y

        return (self.odom_x, self.odom_y, self.odom_theta, v_robot, omega_wheels)

    def publish_odometry(self, current_time, v_linear, omega):
        """Publish nav_msgs/Odometry message."""
        odom_msg = Odometry()
        odom_msg.header.stamp = current_time.to_msg()
        odom_msg.header.frame_id = "odom"
        odom_msg.child_frame_id = "base_link"

        # Pose (position + orientation)
        odom_msg.pose.pose.position.x = self.odom_x
        odom_msg.pose.pose.position.y = self.odom_y
        odom_msg.pose.pose.position.z = 0.25  # Standing height (constant)

        if self.latest_imu:
            odom_msg.pose.pose.orientation = self.latest_imu.orientation
        else:
            # Fallback quaternion from integrated theta
            q = self.quaternion_from_euler(0, 0, self.odom_theta)
            odom_msg.pose.pose.orientation.x = q[0]
            odom_msg.pose.pose.orientation.y = q[1]
            odom_msg.pose.pose.orientation.z = q[2]
            odom_msg.pose.pose.orientation.w = q[3]

        # Twist (velocities in robot frame)
        odom_msg.twist.twist.linear.x = v_linear   # m/s
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.linear.z = 0.0
        odom_msg.twist.twist.angular.x = 0.0
        odom_msg.twist.twist.angular.y = 0.0
        odom_msg.twist.twist.angular.z = omega     # rad/s

        # Covariance (optional, set to small values for now)
        # 6x6 covariance matrix for pose and twist (36 elements each)
        # Diagonal elements: variance in x, y, z, roll, pitch, yaw
        odom_msg.pose.covariance = [
            0.01, 0.0, 0.0, 0.0, 0.0, 0.0,  # x variance
            0.0, 0.01, 0.0, 0.0, 0.0, 0.0,  # y variance
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,   # z (not used)
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,   # roll/pitch (from IMU)
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,   # roll/pitch
            0.0, 0.0, 0.0, 0.0, 0.0, 0.05   # yaw variance
        ]

        odom_msg.twist.covariance = [0.0] * 36  # Can refine later

        self.odom_pub.publish(odom_msg)

    def update_trajectory_path(self, current_time):
        """Add current pose to trajectory path (downsampled)."""
        # Downsample to reduce path size and network bandwidth
        self.path_downsample_counter += 1
        if self.path_downsample_counter >= self.PATH_DOWNSAMPLE_RATE:
            self.path_downsample_counter = 0

            pose = PoseStamped()
            pose.header.stamp = current_time.to_msg()
            pose.header.frame_id = "map"
            pose.pose.position.x = self.odom_x
            pose.pose.position.y = self.odom_y
            pose.pose.position.z = 0.01  # Slightly above ground to avoid z-fighting

            if self.latest_imu:
                pose.pose.orientation = self.latest_imu.orientation
            else:
                q = self.quaternion_from_euler(0, 0, self.odom_theta)
                pose.pose.orientation.x = q[0]
                pose.pose.orientation.y = q[1]
                pose.pose.orientation.z = q[2]
                pose.pose.orientation.w = q[3]

            self.trajectory_path.poses.append(pose)

            # Limit trajectory length to prevent memory issues
            if len(self.trajectory_path.poses) > 1000:
                self.trajectory_path.poses.pop(0)

        # Publish path (at full 50Hz, but content is downsampled)
        self.trajectory_path.header.stamp = current_time.to_msg()
        self.path_pub.publish(self.trajectory_path)

    def publish_direction_arrow(self, current_time):
        """Publish arrow marker showing robot heading."""
        marker = Marker()
        marker.header.stamp = current_time.to_msg()
        marker.header.frame_id = "map"
        marker.ns = "direction_arrow"
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        # Arrow position and orientation
        marker.pose.position.x = self.odom_x
        marker.pose.position.y = self.odom_y
        marker.pose.position.z = 0.25  # At robot height

        if self.latest_imu:
            marker.pose.orientation = self.latest_imu.orientation
        else:
            q = self.quaternion_from_euler(0, 0, self.odom_theta)
            marker.pose.orientation.x = q[0]
            marker.pose.orientation.y = q[1]
            marker.pose.orientation.z = q[2]
            marker.pose.orientation.w = q[3]

        # Arrow scale (length, width, height)
        marker.scale.x = 0.2  # Length (arrow points in +X direction)
        marker.scale.y = 0.05 # Shaft diameter
        marker.scale.z = 0.05 # Head diameter

        # Color (red arrow for visibility)
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        marker.lifetime.sec = 0  # Persist forever

        self.marker_pub.publish(marker)

    def uint_to_float(self, x_int, x_min, x_max, bits):
        """Convert unsigned int to float given range and bits."""
        span = x_max - x_min
        offset = x_min
        return (float(x_int) * span / float((1 << bits) - 1)) + offset

    def decode_mit_command(self, data):
        """
        Decode MIT Command from 8 bytes of CAN data.
        Format matching CyberGear MIT protocol:
        data[0,1] = p_des (16-bit position)
        data[2,3] = v_des (12-bit velocity)
        data[4,5] = kp (12-bit)
        data[6,7] = kd (12-bit) + t_ff (12-bit torque in lower bits)

        Returns: (position_rad, velocity_rad_s, torque_nm)
        """
        if len(data) < 8:
            return (0.0, 0.0, 0.0)

        # Position (16-bit)
        p_int = (data[0] << 8) | data[1]
        p_des_turns = self.uint_to_float(p_int, self.P_MIN, self.P_MAX, 16)
        p_des_rad = p_des_turns * 2 * math.pi

        # Velocity (12-bit, upper 12 bits of data[2,3])
        v_int = (data[2] << 4) | (data[3] >> 4)
        v_des_turns_s = self.uint_to_float(v_int, self.V_MIN, self.V_MAX, 12)
        v_des_rad_s = v_des_turns_s * 2 * math.pi

        # Torque feedforward (12-bit, lower 12 bits of data[6,7])
        # Assuming torque range -12 to 12 Nm
        t_int = ((data[6] & 0x0F) << 8) | data[7]
        t_ff_nm = self.uint_to_float(t_int, -12.0, 12.0, 12)

        return (p_des_rad, v_des_rad_s, t_ff_nm)

    def process_obstacle_packet(self, data):
        """Process an AI obstacle avoidance packet (type=2) — monitoring only.

        Board runs closed-loop: AI→CR8 via RPMsg. This packet is sent
        via UDP for PC monitoring/debug only. No control actions taken here.
        """
        try:
            if len(data) < 23:
                return

            (header, pkt_type, angular_z, linear_x, jump_trigger,
             num_detections, nearest_distance, timestamp_ms) = struct.unpack(
                '<IBffBBfI', data[:23])

            # Log immediately when person is being avoided, periodically otherwise
            self.obstacle_pkt_count += 1
            if angular_z != 0.0 or linear_x != 0.0:
                self.get_logger().info(
                    f"[AI PERSON-AVOID] steer={angular_z:+.2f} rad/s, "
                    f"speed={linear_x:.2f} m/s, dist={nearest_distance:.2f}m")
            elif self.obstacle_pkt_count % 30 == 0:
                person_in_frame = nearest_distance > 0.0
                status = f"person visible (dist={nearest_distance:.2f}m, not in path)" if person_in_frame else "no person"
                self.get_logger().info(
                    f"[AI Monitor] {num_detections} objects total | {status}")

        except Exception as e:
            self.get_logger().error(f"Error processing obstacle packet: {e}")

    def process_hil_packet(self, data):
        """Process a HIL packet and update motor states."""
        try:
            # Minimum packet: Header(4) + Type(1) = 5 bytes
            if len(data) < 5:
                return

            header, pkt_type = struct.unpack('<IB', data[:5])

            if header != 0x48494C42:  # HILB
                return

            # Dispatch on packet type
            if pkt_type == 2:
                # AI Obstacle Avoidance packet
                self.process_obstacle_packet(data)
                return

            # Type 0 (TX cmd) and Type 1 (RX feedback): CAN frame packets
            # Expected HilPacket size: >= 19 bytes (Header + Type + CanFrame)
            if len(data) < 19:
                return

            # Re-unpack full CAN packet
            header, pkt_type, frame_id, frame_data, dlc, is_ext = struct.unpack('<IBI8sBB', data[:19])

            # Extract Node ID (Bits 5-9)
            # In plugin: nodeId = (canId >> 5) & 0x1F;
            node_id = (frame_id >> 5) & 0x1F
            cmd_id = frame_id & 0x1F
            
            if node_id < 1 or node_id > 6:
                return
            
            motor_idx = node_id - 1
            
            # If command is SET_MIT (23) -> Decode
            if cmd_id == 23:
                # Decode Data
                frame_bytes = bytearray(frame_data)
                pos_rad, vel_rad_s, torque_nm = self.decode_mit_command(frame_bytes)

                # Capture initial positions on first packet (for relative positioning)
                if self.motor_initial_positions[motor_idx] is None:
                    self.motor_initial_positions[motor_idx] = pos_rad
                    self.get_logger().info(f"Captured initial position for motor {motor_idx+1}: {pos_rad:.4f} rad")

                with self.motor_lock:
                    # For wheel motors (indices 4, 5), use torque as velocity command
                    # (Firmware sends balance torque which acts as velocity setpoint)
                    if motor_idx == 4 or motor_idx == 5:
                        velocity = torque_nm * self.motor_directions[motor_idx]
                        self.motor_velocities[motor_idx] = velocity

                    else:
                        # For leg motors, use position relative to initial position
                        # This makes robot start at "zero" pose in RViz
                        relative_pos = (pos_rad - self.motor_initial_positions[motor_idx]) * self.motor_directions[motor_idx]
                        self.motor_positions[motor_idx] = relative_pos

            # Check if all initial positions have been captured
            if not self.initial_capture_complete:
                if all(pos is not None for pos in self.motor_initial_positions):
                    self.initial_capture_complete = True
                    self.get_logger().info("✅ Initial position capture complete. Robot will now show relative motion from zero pose.")

            # Log periodically
            pass # Logging handled in caller

        except Exception as e:
            self.get_logger().error(f"Error unpacking HIL packet: {e}")
    
    def udp_receive_loop(self):
        """Thread function to receive UDP packets."""
        while self.running:
            try:
                data, addr = self.udp_sock.recvfrom(1024)
                self.process_hil_packet(data)
                
                # self.pkt_count += 1
                # if self.pkt_count % 100 == 0:
                #     self.get_logger().info(f"Received {self.pkt_count} HIL packets. M1 POS: {self.motor_positions[0]:.4f} rad")
                    
            except socket.timeout:
                continue
            except Exception as e:
                self.get_logger().warn(f"UDP receive error: {e}")

    def registration_heartbeat_loop(self):
        """Periodically register host IP so board can unicast HIL packets."""
        while self.running and not self.shutdown_event.is_set():
            try:
                self.registration_sock.sendto(
                    self.registration_msg, (self.board_ip, self.register_port))
            except Exception as e:
                now = time.monotonic()
                if now >= self.next_registration_warn_time:
                    self.get_logger().warn(
                        f"Registration heartbeat failed to {self.board_ip}:{self.register_port}: {e}")
                    self.next_registration_warn_time = now + self.registration_warn_interval
            self.shutdown_event.wait(timeout=self.heartbeat_interval)
    
    def solve_5bar_fk(self, alpha, beta, mirror_x=False):
        """
        Solve Forward Kinematics for one leg (5-bar linkage).
        
        Args:
            alpha (float): Front motor angle (radians)
            beta (float): Back motor angle (radians)
            mirror_x (bool): True for left leg (mirrors X calcs if symmetric) 
                             OR depends on URDF frame. 
                             Based on user plan: "left leg mirrors alpha/beta and X output" 
                             BUT standard URDF usually mirrors Y axis. 
                             Let's follow the provided algorithm assuming 2D projection.
        
        Returns:
            tuple: (l1_angle, l4_angle) - Passive joint angles
        """
        # Constants
        L1 = 0.15   # Thigh length
        L2 = 0.24   # Front Shank length (virtual/rod)
        L3 = 0.24   # Back Shank length
        L4 = 0.15   # Back Thigh length
        L5 = 0.085  # Motor spacing
        
        # User defined algorithm says:
        # A = (L5/2, 0)     # Front motor
        # E = (-L5/2, 0)    # Back motor
        # Note: URDF Origins:
        # Left Front:  x = 0.0425  (~ L5/2)
        # Left Back:   x = -0.0425 (~ -L5/2)
        
        Ax, Ay = L5/2.0, 0.0
        Ex, Ey = -L5/2.0, 0.0
        
        # Motor angles alpha, beta.
        # URDF Axis is Z=-1. So positive rotation is clockwise in local frame?
        # User says: "All motor_link joints have axis z=-1, so URDF rotation = Rz(-angle)"
        # NOTE: hill_joint_state_bridge ALREADY applies offset PI to motor_positions.
        
        # Thigh endpoints (B and D)
        # B = A + (L1*cos(alpha), -L1*sin(alpha))  <-- signs from user plan
        # D = E + (-L4*cos(beta), L4*sin(beta))
        
        Bx = Ax + L1 * math.cos(alpha)
        By = Ay - L1 * math.sin(alpha)
        
        Dx = Ex - L4 * math.cos(beta)
        Dy = Ey + L4 * math.sin(beta)
        
        # Find foot point C (intersection of two circles: B-L2 and D-L3)
        # Distance BD
        BD = math.sqrt((Dx - Bx)**2 + (Dy - By)**2)
        
        # Check domain
        if BD > (L2 + L3) or BD == 0:
            # Unreachable or singular
            return 0.0, 0.0
            
        # Angle phi of vector BD
        phi = math.atan2(Dy - By, Dx - Bx)
        
        # Law of cosines for triangle B-C-D
        # L3^2 = L2^2 + BD^2 - 2*L2*BD*cos(angle_B)
        cos_angle_B = (L2**2 + BD**2 - L3**2) / (2 * L2 * BD)
        
        # Clamp to [-1, 1]
        cos_angle_B = max(-1.0, min(1.0, cos_angle_B))
        angle_B = math.acos(cos_angle_B)
        
        # Two solutions for intersection. We want the one "below" (Cy < 0)
        # theta_front = phi - angle_B   (or phi + angle_B)
        
        # Try solution 1:
        gamma1 = phi - angle_B
        Cx1 = Bx + L2 * math.cos(gamma1)
        Cy1 = By + L2 * math.sin(gamma1)
        
        # Try solution 2:
        gamma2 = phi + angle_B
        Cx2 = Bx + L2 * math.cos(gamma2)
        Cy2 = By + L2 * math.sin(gamma2)
        
        # Pick the one with lower Y (assuming Y-up is 0, so negative is down)
        # In URDF logic provided: "Choose solution where foot is BELOW body (Cy < 0)"
        if Cy1 < Cy2:
            Cx, Cy = Cx1, Cy1
            theta_front_abs = gamma1
        else:
            Cx, Cy = Cx2, Cy2
            theta_front_abs = gamma2
            
        # Back shank absolute angle
        theta_back_abs = math.atan2(Cy - Dy, Cx - Dx)
        
        # Passive joint angles computation (relative to parent)
        # l1_angle = -theta_front_abs - alpha
        l1_angle = -theta_front_abs - alpha
        
        # l4_angle = theta_back_abs + beta
        l4_angle = theta_back_abs + beta
        
        return l1_angle, l4_angle

    def compute_link_positions(self):
        """Compute passive link joint positions based on motor positions."""
        
        # Get active motor angles (already offset by PI from the bridge init)
        # Indices: 
        # 0: left_front, 1: left_back
        # 2: right_front, 3: right_back
        
        lf_theta = self.motor_positions[0]
        lb_theta = self.motor_positions[1]
        rf_theta = self.motor_positions[2]
        rb_theta = self.motor_positions[3]
        
        # Left Leg FK
        l1_left, l4_left = self.solve_5bar_fk(lf_theta, lb_theta, mirror_x=False)
        
        # Right Leg FK
        # Note: Right leg usually mirrors constraints. 
        # If URDF defines right joints with z=-1 and same geometry, logic implies:
        # We might need to handle mirroring if the output looks wrong.
        # Given "Kinematics.cpp" usually handles leg index, let's try direct application first.
        # But if the robot is symmetric, the math might need sign flips for right side inputs?
        # The User's plan says: "left leg mirrors alpha/beta and X output".
        # Let's try direct first. The inputs `alpha` and `beta` are joint angles. 
        # If right motor spins same way for forward motion?
        l1_right, l4_right = self.solve_5bar_fk(rf_theta, rb_theta, mirror_x=True)
        
        return [0.0, l4_left, 0.0, 0.0, l4_right, 0.0]
    
    def publish_joint_states(self):
        """Publish current joint states to ROS2."""
        current_time = self.get_clock().now()
        dt = (current_time - self.last_update_time).nanoseconds / 1e9
        self.last_update_time = current_time

        # Take a snapshot of motor data under lock (prevents jitter from UDP thread)
        with self.motor_lock:
            positions_snapshot = list(self.motor_positions)
            velocities_snapshot = list(self.motor_velocities)

        # Integrate wheel velocities to positions
        self.wheel_positions_integrated[0] += velocities_snapshot[4] * dt  # Left wheel
        self.wheel_positions_integrated[1] += velocities_snapshot[5] * dt  # Right wheel

        # Set wheel positions from integrated values
        positions_snapshot[4] = self.wheel_positions_integrated[0]
        positions_snapshot[5] = self.wheel_positions_integrated[1]

        # ========== Compute Odometry ==========
        x, y, theta, v_linear, omega = self.compute_odometry(dt)

        # Publish odometry message
        self.publish_odometry(current_time, v_linear, omega)

        # Update and publish trajectory path
        self.update_trajectory_path(current_time)

        # Publish direction arrow marker (downsample to 10Hz for network efficiency)
        if self.publish_counter % 5 == 0:
            self.publish_direction_arrow(current_time)

        self.publish_counter += 1

        # ========== Publish Joint States ==========
        # Use consistent timestamp for both joint_states and TF
        stamp = current_time.to_msg()

        msg = JointState()
        msg.header.stamp = stamp
        msg.header.frame_id = "base_link"

        # Motor joints (use snapshot to avoid mid-update reads)
        msg.name = list(self.JOINT_NAMES)
        msg.position = list(positions_snapshot)
        msg.velocity = list(velocities_snapshot)
        msg.effort = [0.0] * len(self.JOINT_NAMES)

        # Add link joints (computed from snapshot positions)
        # Temporarily set motor_positions to snapshot for FK computation
        orig_positions = self.motor_positions
        self.motor_positions = positions_snapshot
        link_positions = self.compute_link_positions()
        self.motor_positions = orig_positions

        msg.name.extend(self.LINK_JOINTS)
        msg.position.extend(link_positions)
        msg.velocity.extend([0.0] * len(self.LINK_JOINTS))
        msg.effort.extend([0.0] * len(self.LINK_JOINTS))

        self.joint_pub.publish(msg)

        # ========== TF Broadcasting with Odometry ==========
        # Use same 'stamp' as joint_states for synchronized visualization
        # Broadcast map → odom (static identity transform)
        t_map_odom = TransformStamped()
        t_map_odom.header.stamp = stamp
        t_map_odom.header.frame_id = "map"
        t_map_odom.child_frame_id = "odom"
        t_map_odom.transform.translation.x = 0.0
        t_map_odom.transform.translation.y = 0.0
        t_map_odom.transform.translation.z = 0.0
        t_map_odom.transform.rotation.w = 1.0  # Identity quaternion
        self.tf_broadcaster.sendTransform(t_map_odom)

        # Broadcast odom → base_link (with odometry position)
        t_odom_base = TransformStamped()
        t_odom_base.header.stamp = stamp
        t_odom_base.header.frame_id = "odom"
        t_odom_base.child_frame_id = "base_link"

        # Position from odometry computation
        t_odom_base.transform.translation.x = self.odom_x
        t_odom_base.transform.translation.y = self.odom_y
        t_odom_base.transform.translation.z = 0.25  # Standing height

        # Orientation from IMU (or fallback to integrated theta)
        if self.latest_imu:
            t_odom_base.transform.rotation = self.latest_imu.orientation
        else:
            q = self.quaternion_from_euler(0, 0, self.odom_theta)
            t_odom_base.transform.rotation.x = q[0]
            t_odom_base.transform.rotation.y = q[1]
            t_odom_base.transform.rotation.z = q[2]
            t_odom_base.transform.rotation.w = q[3]

        self.tf_broadcaster.sendTransform(t_odom_base)
    
    def destroy_node(self):
        """Cleanup on shutdown."""
        self.running = False
        self.shutdown_event.set()
        self.udp_thread.join(timeout=1.0)
        self.heartbeat_thread.join(timeout=1.0)
        try:
            self.udp_sock.close()
        except Exception:
            pass
        try:
            self.registration_sock.close()
        except Exception:
            pass
        super().destroy_node()


def parse_args():
    default_board_ip = os.getenv('RDK_IP') or os.getenv('BOARD_IP') or '192.168.1.140'
    parser = argparse.ArgumentParser(
        description='HIL Joint State Bridge - UDP HIL packets to ROS2 /joint_states')
    parser.add_argument(
        '--board', type=str, default=default_board_ip,
        help=f'Board IP for registration heartbeat (default: {default_board_ip})')
    parser.add_argument(
        '--register-port', type=int, default=50001,
        help='Board UDP port used for host IP registration (default: 50001)')
    parser.add_argument(
        '--heartbeat-interval', type=float, default=2.0,
        help='Registration heartbeat interval in seconds (default: 2.0)')
    parser.add_argument(
        '--listen-port', type=int, default=55000,
        help='UDP port to listen for HIL packets (default: 55000)')
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()

    heartbeat_interval = args.heartbeat_interval if args.heartbeat_interval > 0.0 else 2.0
    if heartbeat_interval != args.heartbeat_interval:
        print("[hil_joint_state_bridge] Invalid --heartbeat-interval, fallback to 2.0s")

    register_port = args.register_port if args.register_port > 0 else 50001
    if register_port != args.register_port:
        print("[hil_joint_state_bridge] Invalid --register-port, fallback to 50001")

    listen_port = args.listen_port if args.listen_port > 0 else 55000
    if listen_port != args.listen_port:
        print("[hil_joint_state_bridge] Invalid --listen-port, fallback to 55000")

    node = HilJointStateBridge(
        board_ip=args.board,
        register_port=register_port,
        heartbeat_interval=heartbeat_interval,
        listen_port=listen_port
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
