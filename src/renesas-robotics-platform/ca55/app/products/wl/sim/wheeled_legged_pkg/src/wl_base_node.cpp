/*
 * ROS2 IMU Data Publisher Node
 * This node creates a timer to publish simulated IMU data at 50Hz
 * Message Type: sensor_msgs/msg/Imu
 * Topic Name: /imu/data
 * Frame ID: imu_link
 * Added: Serial task execution thread
 * Added: Robot motion control subscription
 * Added: Joint state subscription
 * Added: Odometry data publication
 */

// ROS2 core library
#include <rclcpp/rclcpp.hpp>
// IMU message type
#include <sensor_msgs/msg/imu.hpp>
// Motion control message type
#include <geometry_msgs/msg/twist.hpp>
// Joint state message type
#include <sensor_msgs/msg/joint_state.hpp>
// Odometry message type
#include <nav_msgs/msg/odometry.hpp>
// Math library (sin, cos, etc.)
#include <cmath>
// Time library
#include <chrono>
// Thread support
#include <thread>
// Mutex
#include <mutex>
// Include joint trajectory message header for controlling robot joint motion
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include <algorithm> 
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <iostream>
#include <vector>
#include <string>
#include <termios.h>  // For B1000000 baud rate definition
#include <limits>
#include <unistd.h>   // Added: for close() function
#include <fcntl.h>    // Added: for file control operations
#include <errno.h>    // Added: for error handling
#include "robot_functions.h"
#include "std_msgs/msg/int16_multi_array.hpp"

const double Default_Height = 0.33f; 
const double LEG_MIN_LOW = 0.14f;   // Leg min height
const double LEG_MAX_HIGH = 0.36f;   // Leg max height
const double  Pitch_limits  = 35.0f; 
const double  Roll_limits  = 15.0f; 

const float  Timeout_threshold  = 1.0f; // Subscription topic update timeout

#define MOCK_MODE_ENABLED 1  // Uncomment to enable Mock Mode compilation logic

typedef struct {
    rclcpp::Time current_time;
    rclcpp::Time  last_time;
    float dt;
} Time_dt_t;

// Use time literals (e.g. 20ms)
using namespace std::chrono_literals;

// Leg-wheel class, inheriting from rclcpp::Node
class Legwheel : public rclcpp::Node
{
public:
    // Constructor
    Legwheel()
    : Node("wl_base_node"),  // Node name
      cmd_joint_updated_sign_(false),      // Declared line 903
      cmd_updated_vel_(false),             // Declared line 909
      body_posture_sub_(nullptr),          // Declared line 912
      joint_positions_({}),                // Declared line 913
      joint_velocities_({}),               // Declared line 914
      joint_efforts_({}),                  // Declared line 915
      cmd_posture_updated_sign_(false),    // Declared line 917
      serial_mutex_(),                     // Declared line 921
      stop_serial_task_(false),            // Declared line 922
      serial_fd_(-1),                      // Declared line 923
      serial_selected_(false),             // Declared line 924
      last_odom_time_(this->get_clock()->now()), // Declared line 927
      get_ComWheelLegged(),                // Declared line 933
      Robot_Mode_(0),                      // Declared line 935
      mock_mode_(false)
    {
        // Initialize mock_mode parameter
#ifdef MOCK_MODE_ENABLED
        mock_mode_ = this->declare_parameter("mock_mode", true); // Default true if macro enabled
#else
        mock_mode_ = this->declare_parameter("mock_mode", false);
#endif
        RCLCPP_INFO(this->get_logger(), "Checking Mock Mode... Value: %s", mock_mode_ ? "TRUE" : "FALSE");

        if (mock_mode_) {
            RCLCPP_WARN(this->get_logger(), "Starting in MOCK MODE. Serial communication disabled.");
            serial_selected_ = true; // Allow node to start without serial
        } else {
            // Step 1: Serial port selection
            selectSerialPort();
        }
        
        // If serial selection successful (or mock mode), initialize ROS2 components
        if (serial_selected_) 
        {
            initROSComponents();
        } 
        else 
        {
            RCLCPP_ERROR(this->get_logger(), "Serial selection failed, node cannot start normally");
            // Appropriate error handling logic can be added here
        }
    }

    // Destructor
    ~Legwheel()
    {
        // ===================== Safely stop serial thread =====================
        {
            std::lock_guard<std::mutex> lock(serial_mutex_);
            stop_serial_task_ = true;
        }
        
        if (serial_thread_.joinable()) {
            serial_thread_.join();
            RCLCPP_INFO(this->get_logger(), "Serial task thread stopped");
        }
        
        // Close serial port
        if (serial_fd_ != -1) {
            close(serial_fd_);
            RCLCPP_INFO(this->get_logger(), "Serial port closed");
        }
    }

private:
    // Serial selection function
    void selectSerialPort()
    {
        RCLCPP_INFO(this->get_logger(), "Starting serial port selection...");
        
        std::vector<std::string> ports = listSerialPorts();
        int selectedPortIndex = -1;
        char choice;
        bool quitProgram = false;
        bool restartSelection = true;

        // Main selection loop: handle serial selection
        while (!quitProgram && restartSelection) 
        {
            restartSelection = false;
            
            // Handle no available serial ports
            if (ports.empty()) 
            {
                std::cout << "\nNo available serial ports found!" << std::endl;
                std::cout << "Press [R] to rescan or [Q] to quit: ";
                std::cin >> choice;
                choice = std::toupper(choice);
                
                if (choice == 'R') {
                    ports = listSerialPorts();
                    restartSelection = true;
                    continue;
                } else if (choice == 'Q') {
                    quitProgram = true;
                    break;
                }
            }
            
            // Display menu and get user selection
            std::cout << "\nAvailable serial ports:" << std::endl;
            for (size_t i = 0; i < ports.size(); i++) {
                std::cout << "[" << i+1 << "] " << ports[i] << std::endl;
            }
            std::cout << "[R] Rescan" << std::endl;
            std::cout << "[Q] Quit" << std::endl;
            std::cout << "Please select serial port: ";
            std::cin >> choice;
            choice = std::toupper(choice);
            
            // Handle user selection
            if (choice == 'Q') {
                quitProgram = true;
            } 
            else if (choice == 'R') {
                ports = listSerialPorts();
                restartSelection = true;
            } 
            else if (std::isdigit(choice)) {
                // Convert char to numeric index
                int index = choice - '1';
                
                // Verify index validity
                if (index >= 0 && static_cast<size_t>(index) < ports.size()) {
                    selectedPortIndex = index;
                    std::cout << "\nOpening: " << ports[selectedPortIndex] << "..." << std::endl;
                    
                    // Attempt to open serial port (Baudrate 2000000)
                    serial_fd_ = openSerialPort(ports[selectedPortIndex], B2000000);
                    
                    if (serial_fd_ != -1) {
                        std::cout << "Successfully opened serial port: " << ports[selectedPortIndex] << std::endl;
                        std::cout << "Baudrate: 1000000" << std::endl;
                        serial_selected_ = true;
                        restartSelection = false; // Successfully opened, exit selection loop
                    } else {
                        std::cout << "Failed to open serial port, please retry or select another port" << std::endl;
                        restartSelection = true; // Show selection menu again
                    }
                } else {
                    std::cout << "Invalid selection! Please try again." << std::endl;
                    restartSelection = true;
                }
            } 
            else 
            {
                std::cout << "Invalid selection! Please try again." << std::endl;
                restartSelection = true;
            }
            
            // Clear input buffer
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        
        if (quitProgram) 
        {
            RCLCPP_INFO(this->get_logger(), "User chose to quit program");
            // Appropriate exit logic can be added here
        }
    }
    
    // Initialize ROS2 components
    void initROSComponents()
    {
        // Create publisher, topic /imu/data, queue size 10
        imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);
        
        // ===================== Added: Odometry publisher =====================
        odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        
        // Create publisher for "sbus_channels" topic, queue size 10
        sbus_publisher_ = this->create_publisher<std_msgs::msg::Int16MultiArray>("/sbus_channels", 10);    // RC 10-channel raw data

        // Initialize joint names
        g_joint_names = {
            "left_front_joint_link",
            "left_back_joint_link",
            "right_front_joint_link",
            "right_back_joint_link",
            "left_wheel_joint_link",
            "right_wheel_joint_link",
            // Added linkage joints to maintain TF tree validity
            "left_l1_joint_link",
            "left_l4_joint_link",
            "right_l1_joint_link",
            "right_l4_joint_link"
        };

        // Verify joint count
        if (g_joint_names.size() != MotorID::TOTAL_COUNT) {
            // It's expected to vary now as we include passive linkage joints
            // RCLCPP_INFO(this->get_logger(), "Joint names count mismatch with total motors!");
        }
        // Create publisher
        g_publisher = this->create_publisher<sensor_msgs::msg::JointState>("/robot_joint_states", 10);

        // ===================== Added: TF Broadcaster =====================
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Create subscriber for "joint_commands" topic     /cmd_robot_joint
        cmd_joint_subscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/cmd_robot_joint",10,std::bind(&Legwheel::joint_control_callback, this, std::placeholders::_1)// Subscribe to joint control
        );


        // ===================== Added: Motion control subscription =====================
        // Create subscriber for /cmd_vel topic, queue size 10
        cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, std::bind(&Legwheel::cmd_vel_callback, this, std::placeholders::_1));// Control robot linear X speed (m/s), angular Z speed (rad/s)
        
        // ===================== Added: Joint state subscription =====================
        // Create subscriber for /cmd_posture topic, queue size 10
        body_posture_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "/cmd_posture", 10, std::bind(&Legwheel::joint_state_callback, this, std::placeholders::_1));// Control robot pitch (deg), roll (deg), height (m)
        
        // Create timer
        timer_ = this->create_wall_timer(
            20ms, std::bind(&Legwheel::timer_callback, this));// Periodically publish IMU and Odometry data

        timer2_ = this->create_wall_timer(
            10ms,std::bind(&Legwheel::timer2_callback, this)// Periodically send data to MCU, publish IMU and Odometry
        );
            
        // ===================== Serial task initialization =====================
        // Start serial task thread
        serial_thread_ = std::thread(&Legwheel::serial_task, this);
        
        // Initialize joint data
        joint_positions_ = {Default_Height, 0.0, 0.0};
        joint_velocities_ = {0.0, 0.0, 0.0};
        joint_efforts_ = {0.0, 0.0, 0.0};
        cmd_posture_updated_sign_ = false;

        cmd_joint_updated_sign_ = false;
        
        // Initial odometry info
        odom.angle_speed = 0;
        odom.linear_speed = 0;
        odom.angle = 0;  
        odom.x = 0;
        odom.y = 0;
        cmd_updated_vel_ = false;

        COD_vel_dt.current_time = this->get_clock()->now(); 
        COD_vel_dt.last_time = COD_vel_dt.current_time;

        COD_posture_dt.current_time = this->get_clock()->now();
        COD_posture_dt.last_time = COD_posture_dt.current_time;
        
        TxdMitData_init();

        // Output startup info
        RCLCPP_INFO(this->get_logger(), "IMU Publish Topic: /imu/data");
        RCLCPP_INFO(this->get_logger(), "Odometry Publish Topic: /odom");
        RCLCPP_INFO(this->get_logger(), "RC Publish Topic: /sbus_channels");
        RCLCPP_INFO(this->get_logger(), "Robot Joint State Publish Topic: /robot_joint_states");

        RCLCPP_INFO(this->get_logger(), "Mobile Chassis Velocity Control Subscribe Topic: /cmd_vel");
        RCLCPP_INFO(this->get_logger(), "Mobile Chassis Posture Control Subscribe Topic: /cmd_posture");
        RCLCPP_INFO(this->get_logger(), "Robot Joint Control Subscribe Topic: /cmd_robot_joint");
        
    }


    void TXD_MobileChassis(void)// Send mobile chassis control data
    {
        const size_t dataSize = sizeof(ComWheelLegged_t); 
        
        get_ComWheelLegged.header1 = 123;         // Header 1 (123)
        get_ComWheelLegged.header2 = 45;          // Header 2 (45)
        get_ComWheelLegged.length = dataSize;     // Struct length

        ComWheelLegged.header1 = 123;             // Header 1 (123)
        ComWheelLegged.header2 = 45;              // Header 2 (45)
        ComWheelLegged.length = dataSize;         // Struct length

        if((cmd_posture_updated_sign_ == true)&&(cmd_updated_vel_ == true))
        {
            ComWheelLegged = get_ComWheelLegged;
            get_ComWheelLegged.count++;
            cmd_posture_updated_sign_ = false;
            cmd_updated_vel_ = false;
        }
        else if((cmd_posture_updated_sign_ == true)&&(cmd_updated_vel_ == false))
        {
            ComWheelLegged.leg_length = get_ComWheelLegged.leg_length;
            ComWheelLegged.roll_angle = get_ComWheelLegged.roll_angle;
            ComWheelLegged.pitch_angle = get_ComWheelLegged.pitch_angle; 
            ComWheelLegged.count = get_ComWheelLegged.count; 
            get_ComWheelLegged.count++;
            cmd_posture_updated_sign_ = false;
        }
        else if((cmd_posture_updated_sign_ == false)&&(cmd_updated_vel_ == true))
        {
            ComWheelLegged.linear_velocity = get_ComWheelLegged.linear_velocity;
            ComWheelLegged.angle_velocity = get_ComWheelLegged.angle_velocity;
            ComWheelLegged.count = get_ComWheelLegged.count; 
            get_ComWheelLegged.count++;
            cmd_updated_vel_ = false;
        }

        // Calculate actual time interval
        COD_vel_dt.current_time = this->get_clock()->now();
        COD_vel_dt.dt = (COD_vel_dt.current_time - COD_vel_dt.last_time).seconds();
        
        COD_posture_dt.current_time = this->get_clock()->now();
        COD_posture_dt.dt = (COD_posture_dt.current_time - COD_posture_dt.last_time).seconds();

        if((COD_vel_dt.dt>Timeout_threshold)&&(Timeout_threshold!=0)) 
        {
            ComWheelLegged.linear_velocity = 0;
            ComWheelLegged.angle_velocity = 0;
            //std::cout << " Velocity update timeout\n";
        }
    
        if((COD_posture_dt.dt>Timeout_threshold)&&(Timeout_threshold!=0)) 
        { 
            ComWheelLegged.leg_length = Default_Height;
            ComWheelLegged.roll_angle = 0;
            ComWheelLegged.pitch_angle = 0;
            //std::cout << " Posture update timeout\n";
        }
        
        if(get_ComWheelLegged.count==255)
            get_ComWheelLegged.count = 0; 

        uint8_t dataArray[dataSize];  // Store converted byte data

        size_t copied = TXD_structToArr(ComWheelLegged, dataArray, dataSize);// Copy struct data to byte array
        if (copied > 0) 
        {
            ComWheelLegged.crc = crc16(dataArray, dataSize-2);
            
            copied = TXD_structToArr(ComWheelLegged, dataArray, dataSize);// Copy struct data to byte array

            if (copied > 0) 
            {
                ssize_t bytesWritten = write(serial_fd_, dataArray, dataSize);

                // Check write result
                if (bytesWritten < 0) {
                    // Handle write error
                    perror("Failed to write to serial");
                } else if (static_cast<size_t>(bytesWritten) < dataSize) {
                    // Partial data written, might need retry
                    printf("Warning: Only wrote %zd/%zu bytes\n", bytesWritten, dataSize);
                } else {
                    // Successfully written all data
                    //printf("Successfully written %zd bytes\n", bytesWritten);
                    /*
                    std::cout << std::fixed << std::setprecision(5);
                    std::cout << "joint:\n";
                    std::cout << "  leg_length: " << ComWheelLegged.leg_length << " m\n";
                    std::cout << "  roll_angle: " << ComWheelLegged.roll_angle << " rad\n";
                    std::cout << "  pitch_angle: " << ComWheelLegged.pitch_angle << " rad\n";
                    */
                } 
            }
            else
            {
                perror("Struct to array conversion failed!");
            }
        } 
        else 
        {
            perror("Struct to array conversion failed!");
        }
    }

    void TXD_JointData(void)// Send mobile chassis control data
    {
        const size_t dataSize = sizeof(TX_MIT_Data_t); 

        TX_MIT_Data.header1 = 123;             // Header 1 (123)
        TX_MIT_Data.header2 = 45;              // Header 2 (45)
        TX_MIT_Data.length = dataSize;         // Struct length

        TX_MIT_Data.count++;
        
        if(TX_MIT_Data.count==255)
            TX_MIT_Data.count = 0; 

        uint8_t dataArray[dataSize];  // Store converted byte data

        size_t copied = TXD_joint_structToArr(TX_MIT_Data, dataArray, dataSize);// Copy struct data to byte array
        if (copied > 0) 
        {
            TX_MIT_Data.crc = crc16(dataArray, dataSize-2);
            
            copied = TXD_joint_structToArr(TX_MIT_Data, dataArray, dataSize);// Copy struct data to byte array

            if (copied > 0) 
            {
                ssize_t bytesWritten = write(serial_fd_, dataArray, dataSize);

                // Check write result
                if (bytesWritten < 0) {
                    // Handle write error
                    perror("Failed to write to serial");
                } else if (static_cast<size_t>(bytesWritten) < dataSize) {
                    // Partial data written, might need retry
                    printf("Warning: Only wrote %zd/%zu bytes\n", bytesWritten, dataSize);
                } else {
                    // Successfully written all data
                    //printf("Successfully written %zd bytes\n", bytesWritten);
                } 
            }
            else
            {
                perror("Struct to array conversion failed!");
            }
        } 
        else 
        {
            perror("Struct to array conversion failed!");
        }
    }

    void publish_IMU_Data(void)
    {
        // Create IMU message object
        auto imu_msg = sensor_msgs::msg::Imu();

        //printMilemeterData(ROS_body.milemeter);
        //printImuData(ROS_body.ImuData);

        // ===================== Set message header =====================
        imu_msg.header.stamp = this->now();    // Current timestamp
        imu_msg.header.frame_id = "imu_link";  // Frame ID
        
        // ===================== Orientation data (Quaternion) =====================
        // Simulate rotation over time

        // Set quaternion (Rotation around Z)
        // Note: Should get from real sensor in actual application
        imu_msg.orientation.x = ROS_body.ImuData.q0;
        imu_msg.orientation.y = ROS_body.ImuData.q1;
        imu_msg.orientation.z = ROS_body.ImuData.q2;  // Z component
        imu_msg.orientation.w = ROS_body.ImuData.q3;  // W component
        
        // ===================== Angular velocity data =====================
        // Simulate angular velocity (rad/s)
        imu_msg.angular_velocity.x = ROS_body.ImuData.gyro[0];  // X-axis angular velocity
        imu_msg.angular_velocity.y = ROS_body.ImuData.gyro[1];  // Y-axis angular velocity
        imu_msg.angular_velocity.z = ROS_body.ImuData.gyro[2];              // Z-axis angular velocity
        
        
        // ===================== Linear acceleration data =====================
        // Simulate acceleration (m/s²)
        // Note: Actual IMU Reading includes gravity
        imu_msg.linear_acceleration.x = ROS_body.ImuData.accel[0];   // X-axis acceleration
        imu_msg.linear_acceleration.y = ROS_body.ImuData.accel[1];   // Y-axis acceleration
        imu_msg.linear_acceleration.z = ROS_body.ImuData.accel[2];  // Z-axis acceleration
        
        // Publish IMU message
        imu_publisher_->publish(imu_msg);
    }

    // Timer callback, publish IMU data on trigger
    void timer_callback()
    {
        if (mock_mode_) {
            // ================= MOCK SIMULATION =================
            // 1. Simulate Odometry from cmd_vel
            // Calculate dt
            rclcpp::Time current_time = this->get_clock()->now();
            double dt = (current_time - last_odom_time_).seconds();
            last_odom_time_ = current_time;

            // Use commanded velocities as actual velocities
            ROS_body.milemeter.Speed = get_ComWheelLegged.linear_velocity;
            ROS_body.milemeter.AngularVelocity = get_ComWheelLegged.angle_velocity;

            update_odom(dt);
            publish_odom();

            // 2. Simulate Joint States using Inverse Kinematics
            // =====================================================
            // 5-Bar Linkage Geometry (Approximate from URDF):
            //   - Distance from base center to hip pivot (D): ~0.085m (half of front-back span)
            //   - Upper link (L1): ~0.15m (left_l1_joint_link origin x)
            //   - Lower link (L2): ~0.15m (estimated similar to L1)
            //   - Total leg length when straight: L1 + L2 = 0.30m
            //
            // Inverse Kinematics (Simplified 2-Link model for each motor):
            //   Given desired leg height H (0.14m to 0.36m), solve for motor angle.
            //   Using Law of Cosines: cos(theta) = (L1^2 + H^2 - L2^2) / (2 * L1 * H)
            //   This is a simplification; the 5-bar is more complex but this provides
            //   plausible visual movement.
            // =====================================================
            
            const double L1 = 0.15; // Upper link length (m)
            const double L2 = 0.15; // Lower link length (m)
            const double D = 0.085; // Half of front-back hip pivot distance (m)
            
            double H = std::clamp(static_cast<double>(get_ComWheelLegged.leg_length), LEG_MIN_LOW, LEG_MAX_HIGH);
            double roll_rad = degrees_to_radians(get_ComWheelLegged.roll_angle);
            double pitch_rad = degrees_to_radians(get_ComWheelLegged.pitch_angle);
            
            // Height modifier due to roll/pitch (simplified projection)
            double H_left = H + D * tan(roll_rad);
            double H_right = H - D * tan(roll_rad);
            double H_front_offset = D * tan(pitch_rad);
            
            // Clamp heights to valid range
            H_left = std::clamp(H_left, L1 - L2 + 0.01, L1 + L2 - 0.01);
            H_right = std::clamp(H_right, L1 - L2 + 0.01, L1 + L2 - 0.01);
            
            // Calculate motor angles using Law of Cosines
            auto computeMotorAngle = [&](double h) -> double {
                // Using law of cosines in a triangle where:
                //   - One side is L1 (upper link)
                //   - One side is L2 (lower link)
                //   - The "virtual" side is H (desired height)
                // Angle at the "hip" (motor):
                double cos_val = (L1*L1 + h*h - L2*L2) / (2.0 * L1 * h);
                cos_val = std::clamp(cos_val, -1.0, 1.0); // Clamp for acos safety
                double angle = acos(cos_val); // Radians
                // Convert to degrees
                return radians_to_degrees(angle);
            };
            
            double angle_left_front = computeMotorAngle(H_left + H_front_offset);
            double angle_left_back = computeMotorAngle(H_left - H_front_offset);
            double angle_right_front = computeMotorAngle(H_right + H_front_offset);
            double angle_right_back = computeMotorAngle(H_right - H_front_offset);
            
            // For 5-bar linkage, front and back motors rotate in opposite senses
            // Joint 0: Left Front (positive motor angle)
            ROS_body.MIT_Feedback_Data[0].position = angle_left_front;
            // Joint 1: Left Back (mirrored for 5-bar, so negate)
            ROS_body.MIT_Feedback_Data[1].position = -angle_left_back;
            // Joint 2: Right Front
            ROS_body.MIT_Feedback_Data[2].position = angle_right_front;
            // Joint 3: Right Back (mirrored)
            ROS_body.MIT_Feedback_Data[3].position = -angle_right_back;

            // Mock wheel rotation based on velocity (just for visual effect)
            static double wheel_rotation = 0;
            wheel_rotation += get_ComWheelLegged.linear_velocity * dt / 0.1; // Assume 0.1m radius
            
            // Set wheel positions
            ROS_body.MIT_Feedback_Data[4].position = radians_to_degrees(wheel_rotation);
            ROS_body.MIT_Feedback_Data[5].position = radians_to_degrees(wheel_rotation);
            
            // CRITICAL: Reset update flags so callbacks can update values again
            // In real mode, TXD_MobileChassis resets these, but it's skipped in mock mode
            cmd_posture_updated_sign_ = false;
            cmd_updated_vel_ = false;
            
            publish_JointState();
            publish_IMU_Data(); // Will send 0s or last set values
            
        } else if(Serial_update_flag==1)
        {
            //printMilemeterData(ROS_body.milemeter);
            publish_odom();     // Publish odometry info
            publish_IMU_Data();
            publish_sbus_data();
            publish_JointState();
            Serial_update_flag = 0;
        }
    }


    void timer2_callback()
    {
        if (mock_mode_) return; // Skip serial transmission in mock mode

        if(Robot_Mode_==0)
        {
            TXD_MobileChassis();
            //printMITFeedbackData(ROS_body);
        }
        else
        {
            if(cmd_joint_updated_sign_==true)
            {
                TXD_JointData();  
                //printMitTxdData(TX_MIT_Data);
                cmd_joint_updated_sign_ = false;
            }
        }
    }

    // Callback to handle received joint control messages
    void joint_control_callback(const sensor_msgs::msg::JointState::SharedPtr msg) 
    {
        // Check message data consistency
        if (msg->name.size() != msg->position.size() || 
            msg->name.size() != msg->velocity.size() ||
            msg->name.size() != msg->effort.size())
        {
            RCLCPP_WARN(this->get_logger(), "Mismatched joint state data length");
            return;
        }
        else
        {
            if(cmd_joint_updated_sign_ == false)
            {
                for (size_t i = 0; i < msg->name.size(); ++i)
                {
                    //const std::string& joint_name = msg->name[i];  // Joint name
                    TX_MIT_Data.MIT_Command_Data[i].position = radians_to_degrees(msg->position[i]);            // Joint position (deg)
                    TX_MIT_Data.MIT_Command_Data[i].velocity = radians_to_degrees(msg->velocity[i]);            // Joint velocity (deg/s)
                    TX_MIT_Data.MIT_Command_Data[i].effort = msg->effort[i];                                    // Joint torque (N·m)
                }
                cmd_joint_updated_sign_ = true;
            }
        }
    }

    // ===================== Added: Motion control callback =====================
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        // Acquire mutex to protect control command data
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        // Store received control command
        current_cmd_ = *msg;
        COD_vel_dt.last_time = COD_vel_dt.current_time; 

        if(cmd_updated_vel_ == false)
        {
            get_ComWheelLegged.linear_velocity = msg->linear.x;
            get_ComWheelLegged.angle_velocity = msg->angular.z;
            cmd_updated_vel_ = true;
        }
        /*
        // Print received control command
        RCLCPP_INFO(this->get_logger(), 
                    "Received control command: "
                    "Linear: x=%.2f, y=%.2f, z=%.2f | "
                    "Angular: x=%.2f, y=%.2f, z=%.2f",
                    msg->linear.x, msg->linear.y, msg->linear.z,
                    msg->angular.x, msg->angular.y, msg->angular.z);
        */
    }
  
    // ===================== Added: Joint state callback =====================
    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        // Acquire mutex to protect joint state data
        std::lock_guard<std::mutex> lock(joint_mutex_);
        
        // Assume message contains at least 3 joints
        if (msg->name.size() >= 3 && msg->position.size() >= 3) 
        {
            // Find indices for three joints
            int joint_height_idx = -1, joint_roll_idx = -1, joint_pitching_idx = -1;
            
            for (size_t i = 0; i < msg->name.size(); i++) 
            {
                if (msg->name[i] == "joint_height") joint_height_idx = i;
                if (msg->name[i] == "joint_roll") joint_roll_idx = i;
                if (msg->name[i] == "joint_pitching") joint_pitching_idx = i;
            }
            
            // Update joint data
            if (joint_height_idx != -1 && joint_roll_idx != -1 && joint_pitching_idx != -1) 
            {
                joint_positions_[0] = msg->position[joint_height_idx];
                joint_positions_[1] = msg->position[joint_roll_idx];
                joint_positions_[2] = msg->position[joint_pitching_idx];
                COD_posture_dt.last_time = COD_posture_dt.current_time; 
                
                if(cmd_posture_updated_sign_ == false)
                {
                    get_ComWheelLegged.leg_length = std::clamp(joint_positions_[0], LEG_MIN_LOW, LEG_MAX_HIGH);
                    get_ComWheelLegged.roll_angle = std::clamp(joint_positions_[1], -Roll_limits, Roll_limits);
                    get_ComWheelLegged.pitch_angle = std::clamp(joint_positions_[2], -Pitch_limits, Pitch_limits); 
                    cmd_posture_updated_sign_ = true;
                }

                // Update velocity and effort if available
                if (msg->velocity.size() >= 3) 
                {
                    joint_velocities_[0] = msg->velocity[joint_height_idx];
                    joint_velocities_[1] = msg->velocity[joint_roll_idx];
                    joint_velocities_[2] = msg->velocity[joint_pitching_idx];
                }
                
                if (msg->effort.size() >= 3) 
                {
                    joint_efforts_[0] = msg->effort[joint_height_idx];
                    joint_efforts_[1] = msg->effort[joint_roll_idx];
                    joint_efforts_[2] = msg->effort[joint_pitching_idx];
                }
            }
        } else if (msg->position.size() >= 3) {
            // If no names but 3 positions, assume first 3 are the joints
            joint_positions_[0] = msg->position[0];
            joint_positions_[1] = msg->position[1];
            joint_positions_[2] = msg->position[2];
            
            if (msg->velocity.size() >= 3) {
                joint_velocities_[0] = msg->velocity[0];
                joint_velocities_[1] = msg->velocity[1];
                joint_velocities_[2] = msg->velocity[2];
            }
            
            if (msg->effort.size() >= 3) {
                joint_efforts_[0] = msg->effort[0];
                joint_efforts_[1] = msg->effort[1];
                joint_efforts_[2] = msg->effort[2];
            }
        }
    }
  
    // ===================== Serial task function =====================
    void serial_task()
    {
        // Main communication loop: continuously receive and parse
        while (rclcpp::ok()) 
        {
            // Check stop flag
            {
                std::lock_guard<std::mutex> lock(serial_mutex_);
                if (stop_serial_task_) break;
            }
            
            // Read and parse serial data
            if (serial_fd_ != -1) 
            {
                try {
                    SERIAL_RXT(serial_fd_);  // Read and parse serial data
                    if(Serial_update_flag == 1)
                    {
                        // Calculate actual time interval
                        rclcpp::Time current_time = this->get_clock()->now();
                        double dt = (current_time - last_odom_time_).seconds();
                        last_odom_time_ = current_time;
                        
                        update_odom(dt);    // Update odometry
                        
                        if(ROS_body.Status.status.bits.model==0)
                        {
                            Robot_Mode_ = 0;
                        }
                        else 
                        {
                            Robot_Mode_ = 1;
                        }
                    }
                } 
                catch (const std::exception &e) {
                    RCLCPP_ERROR(this->get_logger(), "Serial communication error: %s", e.what());
                    std::this_thread::sleep_for(1s);  // Wait 1s after exception
                }
            } else {
                // If no serial, wait and retry
                std::this_thread::sleep_for(1s);
            }
            
            // Short sleep to avoid high CPU usage
            std::this_thread::sleep_for(10ms);
        }

        // Close serial port
        if (serial_fd_ != -1) {
            close(serial_fd_);
            serial_fd_ = -1;
            RCLCPP_INFO(this->get_logger(), "Serial port closed");
        }
    }

    void publish_sbus_data()
    {
        auto msg = std_msgs::msg::Int16MultiArray();
        
        // Ensure array size is 10
        msg.data.resize(10);
        
        // Copy SBUS channel data from ros_body to message
        for (int i = 0; i < 10; ++i) {
            msg.data[i] = ROS_body.SBUS_Channels_Data[i];
        }
        
        // Publish message
        sbus_publisher_->publish(msg);
    }

    // ===================== Publish odometry function =====================
    void publish_odom()
    {
        // Check if odometry changed significantly
        //static double last_x = 0, last_y = 0, last_angle = 0;
        //const double pos_threshold = 0.001;  // 1mm
        //const double angle_threshold = 0.001; // Approx 0.057 degrees
        
        //double dx = std::abs(odom.x - last_x);
        //double dy = std::abs(odom.y - last_y);
        //double dangle = std::abs(odom.angle - last_angle);
        
        // Skip publish if change is too small
        //if (dx < pos_threshold && dy < pos_threshold && dangle < angle_threshold) {
        //  return;
        //}
        
        // Update last values
        //last_x = odom.x;
        //last_y = odom.y;
        //last_angle = odom.angle;
        
        // Create odometry message
        auto odom_msg = nav_msgs::msg::Odometry();
        
        // Set message header
        odom_msg.header.stamp = this->now(); // Or use hardware timestamp
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_link";
        
        // Set position
        odom_msg.pose.pose.position.x = odom.x;
        odom_msg.pose.pose.position.y = odom.y;
        odom_msg.pose.pose.position.z = 0.0;
        
        // Convert Euler to Quaternion
        tf2::Quaternion quat;
        quat.setRPY(0, 0, odom.angle);
        odom_msg.pose.pose.orientation.x = quat.x();
        odom_msg.pose.pose.orientation.y = quat.y();
        odom_msg.pose.pose.orientation.z = quat.z();
        odom_msg.pose.pose.orientation.w = quat.w();
        
        // Set velocity
        odom_msg.twist.twist.linear.x = (double)odom.linear_speed;
        odom_msg.twist.twist.linear.y = 0.0;
        odom_msg.twist.twist.linear.z = 0.0;
        odom_msg.twist.twist.angular.z = (double)odom.angle_speed;
        
        // Optimized covariance settings
        odom_msg.pose.covariance[0] = 0.05;   // x variance
        odom_msg.pose.covariance[7] = 0.05;   // y variance
        odom_msg.pose.covariance[14] = 0.1;   // z variance
        odom_msg.pose.covariance[21] = 0.1;   // roll variance
        odom_msg.pose.covariance[28] = 0.1;   // pitch variance
        odom_msg.pose.covariance[35] = 0.03;  // yaw variance

        // Velocity covariance
        odom_msg.twist.covariance[0] = 0.1;   // vx variance
        odom_msg.twist.covariance[7] = 0.1;   // vy variance
        odom_msg.twist.covariance[14] = 0.1;  // vz variance
        odom_msg.twist.covariance[21] = 0.1;  // vroll variance
        odom_msg.twist.covariance[28] = 0.1;  // vpitch variance
        odom_msg.twist.covariance[35] = 0.05; // vyaw variance
        
        // Publish odometry message
        odom_publisher_->publish(odom_msg);

        // ===================== Added: TF Broadcasting =====================
        geometry_msgs::msg::TransformStamped t;

        // Read message content and assign it to corresponding tf variables
        t.header.stamp = odom_msg.header.stamp;
        t.header.frame_id = "odom";
        t.child_frame_id = "base_link";

        // Turtle only exists in 2D, thus we get x and y translation coordinates from the message and set the z coordinate to 0
        t.transform.translation.x = odom.x;
        t.transform.translation.y = odom.y;
        t.transform.translation.z = 0.0;

        // For the same reason, turtle can only rotate around one axis. Default rotation angles in x and y axis are 0
        t.transform.rotation = odom_msg.pose.pose.orientation;

        // Send the transformation
        tf_broadcaster_->sendTransform(t);

        // Publish TF transform
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = odom_msg.header.stamp;
        transform.header.frame_id = "odom";
        transform.child_frame_id = "base_link";
        // Position info (Translation)
        transform.transform.translation.x = odom.x;
        transform.transform.translation.y = odom.y;
        transform.transform.translation.z = 0.0;
        
        // Attitude info (Rotation)   
        transform.transform.rotation = odom_msg.pose.pose.orientation;
        
        // Send transform
        tf_broadcaster_->sendTransform(transform);
    }

    // Publish joint status
    void publish_JointState()
    {
        auto msg = sensor_msgs::msg::JointState();      
        // Set message header
        msg.header.stamp = this->now(); // Or use hardware timestamp
        msg.header.frame_id = "base_link";

        // Joint names
        msg.name = g_joint_names;

        size_t total_joints = g_joint_names.size();
        msg.position.resize(total_joints, 0.0);
        msg.velocity.resize(total_joints, 0.0);
        msg.effort.resize(total_joints, 0.0);

        // Fill Data for 6 Active Motors
        for (int i = 0; i < MotorID::TOTAL_COUNT; ++i)
        {
            msg.position[i] = degrees_to_radians(ROS_body.MIT_Feedback_Data[i].position);
            msg.velocity[i] = degrees_to_radians(ROS_body.MIT_Feedback_Data[i].velocity);
            msg.effort[i]   = ROS_body.MIT_Feedback_Data[i].torque;
        }
        
        // Fill Data for 4 Passive Linkage Joints (Indices 6-9)
        // For visualization, we can keep them at 0 or make them follow main joints
        // Since we don't have the parallel linkage kinematic model here, 0 is safer than random.
        // But 0 might look "broken" if the mechanism physically requires movement.
        // For now, let's leave them at 0.0 and see if wheels appear.
        
        // Publish message
        g_publisher->publish(msg);
    }

    // Modify update_odom to use double for dt
    void update_odom(double dt)
    {
        odom.angle_speed = ROS_body.milemeter.AngularVelocity;
        odom.linear_speed = ROS_body.milemeter.Speed;

        // Integrate angular velocity
        odom.angle += odom.angle_speed * dt;  // 
        TransAngleInPI(odom.angle, odom.angle);

        // Distance car moved
        double dx = odom.linear_speed * dt;

        odom.x += dx * cos(odom.angle);
        odom.y += dx * sin(odom.angle);
    }


    void TransAngleInPI(float angle,float& out_angle)
    {
        if(angle > M_PI)
        {
            out_angle -= 2*M_PI;
        }
        else if(angle < -M_PI)
        {
            out_angle += 2*M_PI;
        }
    }

    // ===================== Member variables =====================
    rclcpp::TimerBase::SharedPtr timer_;        // Timer
    rclcpp::TimerBase::SharedPtr timer2_;        // Timer
    rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr sbus_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;  // IMU publisher
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;  // Odometry publisher

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr g_publisher;
    std::vector<std::string> g_joint_names;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;  // TF transform broadcaster
    
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr cmd_joint_subscriber_;
    bool cmd_joint_updated_sign_;                       // Command update flag (declared first)

    // ===== Added: Motion control members =====
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_; // Motion control subscription
    geometry_msgs::msg::Twist current_cmd_;      // Current control command
    std::mutex cmd_mutex_;                       // Control command mutex
    bool cmd_updated_vel_;                       // Command update flag (declared first)
    
    // ===== Added: Joint state members =====
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr body_posture_sub_; // Body posture subscription
    std::vector<double> joint_positions_;        // Joint positions
    std::vector<double> joint_velocities_;       // Joint velocities
    std::vector<double> joint_efforts_;          // Joint efforts
    std::mutex joint_mutex_;                     // Joint data mutex
    bool cmd_posture_updated_sign_;                       // Command update flag (declared first)
    
    // ===== Serial task members =====
    std::thread serial_thread_;          // Serial task thread
    std::mutex serial_mutex_;            // Mutex validating serial resources
    bool stop_serial_task_;              // Thread stop flag (declared later)
    int serial_fd_;                      // Serial file descriptor
    bool serial_selected_;               // Serial selection success flag
    
    odom_t odom;    // Odometry info
    rclcpp::Time last_odom_time_;  // Store last odometry update time

    Time_dt_t COD_vel_dt;
    Time_dt_t COD_posture_dt;

    ComWheelLegged_t ComWheelLegged;
    ComWheelLegged_t get_ComWheelLegged;

    int Robot_Mode_;// 0: Control mobile chassis, 1: Control motors
    bool mock_mode_; // Flag for simulation/mock mode

};

// Main function
int main(int argc, char * argv[])
{
    // Initialize ROS2
    rclcpp::init(argc, argv);
    
    // Create node and start loop
    auto node = std::make_shared<Legwheel>();
    
    // Spin only if serial selected successfully
    rclcpp::spin(node);
    
    // Shutdown ROS2
    rclcpp::shutdown();
    return 0;
}
