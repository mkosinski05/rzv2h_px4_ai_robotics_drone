/**
 * @file sil_control_node.cpp
 * @brief Software-in-the-Loop Control Node for Wheel-Legged Robot
 *
 * This node runs the balance control algorithm from src/app on PC,
 * using Gazebo simulation for IMU feedback and motor actuation.
 *
 * Architecture:
 *   GazeboImu (subscribes /imu/data) -> ControlTask -> GazeboMotor (publishes commands)
 */

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "GazeboImu.h"
#include "GazeboMotor.h"
#include "core/common/RobotTypes.h"
#include "core/algorithms/PIDController.h"
#include "core/algorithms/MahonyFilter.h"
#include "core/algorithms/Kinematics.h"
#include "core/common/dsp_math.h"

#include <memory>
#include <chrono>
#include <cmath>

using namespace std::chrono_literals;

// PID tuning constants (from ControlTask.cpp)
constexpr float ANGLE_KP = 2.0f;
constexpr float ANGLE_KI = 0.0f;
constexpr float ANGLE_KD = 7.0f;
constexpr float ANGLE_OUTPUT_LIMIT = 11.0f;

constexpr float SPEED_KP = 1.1f;
constexpr float SPEED_KI = 1.1f;
constexpr float SPEED_KD = 0.0f;
constexpr float SPEED_INTEGRAL_LIMIT = 1.0f;

constexpr float YAW_KP = 0.6f;
constexpr float YAW_KI = 2.5f;
constexpr float YAW_KD = 0.0f;
constexpr float YAW_INTEGRAL_LIMIT = 0.5f;

constexpr float CONTROL_DT = 0.001f;
constexpr float TWO_PI = 2.0f * M_PI;

// Height-adaptive gain functions (from ControlTask.cpp)
static inline float calcAdaptiveK1(float heightMm)
{
    return 0.000652f * heightMm * heightMm - 0.207928f * heightMm + 1.964124f;
}
static inline float calcAdaptiveK2(float heightMm)
{
    return 0.000045f * heightMm * heightMm - 0.027259f * heightMm + 1.626482f;
}
static inline float calcAdaptiveK4(float heightMm)
{
    return 0.000006f * heightMm * heightMm - 0.003406f * heightMm - 4.027118f;
}

/**
 * @brief SIL Control Node
 */
class SilControlNode : public rclcpp::Node
{
public:
    SilControlNode() : Node("sil_control_node")
    {
        RCLCPP_INFO(this->get_logger(), "=== SIL Control Node Starting ===");

        // Initialize config
        initConfig();

        // Initialize IMU adapter
        auto shared_this = std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node *) {});
        _gazeboImu = std::make_unique<Drivers::Gazebo::GazeboImu>(shared_this, "/imu/data");
        _gazeboImu->init();

        // Setup motor publishers
        Drivers::Gazebo::GazeboMotor::setupPublishers(shared_this);

        // Create motor adapters
        createMotors(shared_this);

        // Subscribe to cmd_vel and cmd_posture
        _cmdVelSub = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            std::bind(&SilControlNode::cmdVelCallback, this, std::placeholders::_1));

        _cmdPostureSub = this->create_subscription<sensor_msgs::msg::JointState>(
            "/cmd_posture", 10,
            std::bind(&SilControlNode::cmdPostureCallback, this, std::placeholders::_1));

        // Initialize PID controllers
        initPIDControllers();

        // Control loop timer (1kHz)
        _controlTimer = this->create_wall_timer(
            1ms, std::bind(&SilControlNode::controlLoop, this));

        // Logging timer (1Hz)
        _logTimer = this->create_wall_timer(
            1000ms, std::bind(&SilControlNode::logStatus, this));

        RCLCPP_INFO(this->get_logger(), "SIL Control Node initialized");
        RCLCPP_INFO(this->get_logger(), "Waiting for IMU data on /imu/data...");
    }

private:
    void initConfig()
    {
        _config.defaultHeight = 0.25f;
        _config.wheelRadius = 0.085f;
        _config.thighLength = 0.15f;
        _config.shankLength = 0.24f;
        _config.motorSpacing = 0.085f;
        _config.jointAngleDeviation = 0.0f;
        _config.limitPitchAngle = 35.0f;
        _config.limitRollAngle = 15.0f;
    }

    void initPIDControllers()
    {
        _anglePid = std::make_unique<Core::Algorithms::PIDController>(
            Core::Algorithms::PIDController::Config{ANGLE_KP, ANGLE_KI, ANGLE_KD, 0, ANGLE_OUTPUT_LIMIT, CONTROL_DT, false, 0});
        _speedPid = std::make_unique<Core::Algorithms::PIDController>(
            Core::Algorithms::PIDController::Config{SPEED_KP, SPEED_KI, SPEED_KD, SPEED_INTEGRAL_LIMIT, 1.3f, CONTROL_DT, false, 0});
        _yawPid = std::make_unique<Core::Algorithms::PIDController>(
            Core::Algorithms::PIDController::Config{YAW_KP, YAW_KI, YAW_KD, YAW_INTEGRAL_LIMIT, 0, CONTROL_DT, false, 0});
        _mahony = std::make_unique<Core::Algorithms::MahonyFilter>(0.4f, 0.001f);
    }

    void createMotors(rclcpp::Node::SharedPtr node)
    {
        using Drivers::Gazebo::GazeboMotor;
        using Drivers::Gazebo::MotorType;

        // Leg motors (position control)
        _motors[0] = std::make_unique<GazeboMotor>(node, "left_front_joint_link", MotorType::POSITION, 0);
        _motors[1] = std::make_unique<GazeboMotor>(node, "left_back_joint_link", MotorType::POSITION, 1);
        _motors[2] = std::make_unique<GazeboMotor>(node, "right_front_joint_link", MotorType::POSITION, 2);
        _motors[3] = std::make_unique<GazeboMotor>(node, "right_back_joint_link", MotorType::POSITION, 3);

        // Wheel motors (velocity control)
        _motors[4] = std::make_unique<GazeboMotor>(node, "left_wheel_joint_link", MotorType::VELOCITY, 0);
        _motors[5] = std::make_unique<GazeboMotor>(node, "right_wheel_joint_link", MotorType::VELOCITY, 1);

        // Initialize and enable all motors
        for (int i = 0; i < 6; i++)
        {
            _motors[i]->init();
            _motors[i]->enable();
        }
    }

    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        _targetSpeed = static_cast<float>(msg->linear.x);
        _targetYawRate = static_cast<float>(msg->angular.z);
    }

    void cmdPostureCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        // Find joint_height, joint_roll, joint_pitching
        for (size_t i = 0; i < msg->name.size(); i++)
        {
            if (msg->name[i] == "joint_height" && i < msg->position.size())
            {
                _targetHeight = static_cast<float>(msg->position[i]);
            }
        }
    }

    void controlLoop()
    {
        // Read IMU
        Core::Common::ImuData imuData;
        if (!_gazeboImu->read(imuData))
        {
            return; // No IMU data yet
        }

        _imuReceived = true;

        // Update orientation using Mahony filter
        _mahony->update(imuData.gyro[0], imuData.gyro[1], imuData.gyro[2],
                        imuData.accel[0], imuData.accel[1], imuData.accel[2],
                        CONTROL_DT);
        _mahony->getEulerAngles(_currentRoll, _currentPitch, _currentYaw);

        // Tumble detection
        if (std::fabs(_currentPitch) > _config.limitPitchAngle ||
            std::fabs(_currentRoll) > _config.limitRollAngle)
        {
            // Robot fallen - zero all commands
            for (int i = 0; i < 6; i++)
            {
                Core::Common::MitCommandData cmd{};
                _motors[i]->sendCommand(cmd);
            }
            return;
        }

        // --- BALANCE CONTROLLER ---

        // 1. Speed controller: velocity error -> desired pitch
        float speedError = _targetSpeed - _currentLinearSpeed;
        float desiredPitch = _speedPid->compute(speedError, CONTROL_DT);

        // 2. Height-adaptive balance control
        float currentHeightMm = _targetHeight * 1000.0f;
        float K1 = calcAdaptiveK1(currentHeightMm);
        float K2 = calcAdaptiveK2(currentHeightMm);
        float K4 = calcAdaptiveK4(currentHeightMm);

        float pitchRad = (_currentPitch - desiredPitch) * M_PI / 180.0f;
        float pitchRateRad = imuData.gyro[1];

        float balanceTorque = -(K1 * pitchRad + K2 * pitchRateRad + K4 * _currentLinearSpeed);
        balanceTorque += 0.5f * std::sin(pitchRad); // Gravity feedforward
        balanceTorque = std::clamp(balanceTorque, -ANGLE_OUTPUT_LIMIT, ANGLE_OUTPUT_LIMIT);

        // 3. Yaw controller
        float yawError = _targetYawRate - imuData.gyro[2];
        float yawTorqueDiff = _yawPid->compute(yawError, CONTROL_DT);

        // 4. Inverse kinematics for leg motors
        float jointAnglesLeft[2], jointAnglesRight[2];
        Core::Algorithms::Kinematics::solveLeftInverse(0, _targetHeight, _currentPitch, jointAnglesLeft, _config);
        Core::Algorithms::Kinematics::solveRightInverse(0, _targetHeight, _currentPitch, jointAnglesRight, _config);

        // 5. Send commands
        float deviation = _config.jointAngleDeviation;

        // Leg motors (position control)
        Core::Common::MitCommandData legCmd[4];
        legCmd[0].position = (jointAnglesLeft[0] + deviation) / 360.0f;
        legCmd[0].kp = 5.0f;
        legCmd[0].kd = 1.0f;

        legCmd[1].position = (jointAnglesLeft[1] + deviation) / 360.0f;
        legCmd[1].kp = 5.0f;
        legCmd[1].kd = 1.0f;

        legCmd[2].position = (jointAnglesRight[0] + deviation) / 360.0f;
        legCmd[2].kp = 5.0f;
        legCmd[2].kd = 1.0f;

        legCmd[3].position = (jointAnglesRight[1] + deviation) / 360.0f;
        legCmd[3].kp = 5.0f;
        legCmd[3].kd = 1.0f;

        for (int i = 0; i < 4; i++)
        {
            _motors[i]->sendCommand(legCmd[i]);
        }

        // Wheel motors (torque/velocity control for balance)
        Core::Common::MitCommandData wheelCmd[2];
        wheelCmd[0].torqueFf = balanceTorque - yawTorqueDiff; // Left wheel
        wheelCmd[1].torqueFf = balanceTorque + yawTorqueDiff; // Right wheel

        _motors[4]->sendCommand(wheelCmd[0]);
        _motors[5]->sendCommand(wheelCmd[1]);

        _balanceTorque = balanceTorque;
    }

    void logStatus()
    {
        if (!_imuReceived)
        {
            RCLCPP_WARN(this->get_logger(), "Waiting for IMU data...");
            return;
        }

        RCLCPP_INFO(this->get_logger(),
                    "P=%.2f° R=%.2f° Y=%.2f° | BalTorque=%.2f | Target: v=%.2f yaw=%.2f h=%.2f",
                    _currentPitch, _currentRoll, _currentYaw,
                    _balanceTorque, _targetSpeed, _targetYawRate, _targetHeight);
    }

    // IMU
    std::unique_ptr<Drivers::Gazebo::GazeboImu> _gazeboImu;
    bool _imuReceived{false};

    // Motors
    std::unique_ptr<Drivers::Gazebo::GazeboMotor> _motors[6];

    // Controllers
    std::unique_ptr<Core::Algorithms::PIDController> _anglePid;
    std::unique_ptr<Core::Algorithms::PIDController> _speedPid;
    std::unique_ptr<Core::Algorithms::PIDController> _yawPid;
    std::unique_ptr<Core::Algorithms::MahonyFilter> _mahony;

    // Config
    Core::Common::ConfigurationParameter_t _config;

    // State
    float _currentRoll{0.0f};
    float _currentPitch{0.0f};
    float _currentYaw{0.0f};
    float _currentLinearSpeed{0.0f};
    float _balanceTorque{0.0f};

    // Targets
    float _targetSpeed{0.0f};
    float _targetYawRate{0.0f};
    float _targetHeight{0.25f};

    // Subscribers
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr _cmdVelSub;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr _cmdPostureSub;

    // Timers
    rclcpp::TimerBase::SharedPtr _controlTimer;
    rclcpp::TimerBase::SharedPtr _logTimer;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<SilControlNode>();

    RCLCPP_INFO(node->get_logger(), "SIL Control Node running at 1kHz");
    RCLCPP_INFO(node->get_logger(), "Send commands via /cmd_vel and /cmd_posture");

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
