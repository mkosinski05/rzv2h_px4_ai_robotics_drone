#include "GazeboMotor.h"
#include <cmath>

namespace Drivers
{
    namespace Gazebo
    {

        // Static member initialization
        rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr GazeboMotor::_legTrajPub = nullptr;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr GazeboMotor::_wheelVelPub = nullptr;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr GazeboMotor::_jointStateSub = nullptr;
        std::mutex GazeboMotor::_pubMutex;
        std::array<float, 2> GazeboMotor::_wheelVelocities = {0.0f, 0.0f};
        std::vector<std::string> GazeboMotor::_legJointNames;
        std::array<float, 4> GazeboMotor::_legPositions = {0.0f};

        GazeboMotor::GazeboMotor(rclcpp::Node::SharedPtr node,
                                 const std::string &jointName,
                                 MotorType motorType,
                                 int motorIndex)
            : _node(node), _jointName(jointName), _motorType(motorType), _motorIndex(motorIndex)
        {
            std::memset(&_feedback, 0, sizeof(_feedback));
        }

        void GazeboMotor::setupPublishers(rclcpp::Node::SharedPtr node,
                                          const std::string &legTrajTopic,
                                          const std::string &wheelVelTopic,
                                          const std::string &jointStateTopic)
        {
            std::lock_guard<std::mutex> lock(_pubMutex);

            if (!_legTrajPub)
            {
                _legTrajPub = node->create_publisher<trajectory_msgs::msg::JointTrajectory>(legTrajTopic, 10);
                RCLCPP_INFO(node->get_logger(), "GazeboMotor: Publishing leg commands to %s", legTrajTopic.c_str());
            }

            if (!_wheelVelPub)
            {
                _wheelVelPub = node->create_publisher<std_msgs::msg::Float64MultiArray>(wheelVelTopic, 10);
                RCLCPP_INFO(node->get_logger(), "GazeboMotor: Publishing wheel commands to %s", wheelVelTopic.c_str());
            }

            // Initialize leg joint names (must match URDF)
            _legJointNames = {
                "left_front_joint_link",
                "left_back_joint_link",
                "right_front_joint_link",
                "right_back_joint_link"};
        }

        void GazeboMotor::init()
        {
            // Nothing special to init for individual motor
            if (_node)
            {
                RCLCPP_DEBUG(_node->get_logger(), "GazeboMotor: Initialized %s", _jointName.c_str());
            }
        }

        void GazeboMotor::enable()
        {
            _enabled = true;
        }

        void GazeboMotor::disable()
        {
            _enabled = false;
        }

        void GazeboMotor::sendCommand(const Core::Common::MitCommandData &cmd)
        {
            if (!_enabled)
                return;

            std::lock_guard<std::mutex> lock(_pubMutex);

            if (_motorType == MotorType::VELOCITY)
            {
                // Wheel motor - velocity control
                // For wheel motors, we use torqueFf as velocity command (converted appropriately)
                // Since ros2_control velocity controller expects rad/s
                if (_motorIndex == 0)
                {
                    _wheelVelocities[0] = cmd.torqueFf; // Left wheel
                }
                else if (_motorIndex == 1)
                {
                    _wheelVelocities[1] = cmd.torqueFf; // Right wheel
                }

                // Publish wheel velocities
                if (_wheelVelPub)
                {
                    std_msgs::msg::Float64MultiArray msg;
                    msg.data = {_wheelVelocities[0], _wheelVelocities[1]};
                    _wheelVelPub->publish(msg);
                }
            }
            else
            {
                // Leg motor - position control
                // Position is in turns, convert to radians for ros2_control
                float positionRad = cmd.position * 2.0f * M_PI;

                // Update position in shared buffer
                if (_motorIndex >= 0 && _motorIndex < 4)
                {
                    _legPositions[_motorIndex] = positionRad;
                }

                // Publish leg trajectory (all joints at once)
                if (_legTrajPub && _motorIndex == 0)
                { // Only publish once per update cycle
                    trajectory_msgs::msg::JointTrajectory traj;
                    traj.joint_names = _legJointNames;

                    trajectory_msgs::msg::JointTrajectoryPoint point;
                    for (int i = 0; i < 4; i++)
                    {
                        point.positions.push_back(static_cast<double>(_legPositions[i]));
                    }
                    point.time_from_start.sec = 0;
                    point.time_from_start.nanosec = 50000000; // 50ms

                    traj.points.push_back(point);
                    _legTrajPub->publish(traj);
                }
            }
        }

        bool GazeboMotor::getFeedback(Core::Common::MitFeedbackData &feedback)
        {
            std::lock_guard<std::mutex> lock(_feedbackMutex);

            if (!_feedbackReceived)
            {
                return false;
            }

            feedback = _feedback;
            return true;
        }

        void GazeboMotor::setZeroPosition()
        {
            // Reset position offset - for simulation, just set feedback position to zero
            std::lock_guard<std::mutex> lock(_feedbackMutex);
            _feedback.position = 0.0f;
        }

        void GazeboMotor::jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(_feedbackMutex);

            // Find our joint in the message
            for (size_t i = 0; i < msg->name.size(); i++)
            {
                if (msg->name[i] == _jointName)
                {
                    // Position: convert from radians to turns
                    if (i < msg->position.size())
                    {
                        _feedback.position = static_cast<float>(msg->position[i] / (2.0 * M_PI));
                    }
                    // Velocity: convert from rad/s to turns/s
                    if (i < msg->velocity.size())
                    {
                        _feedback.velocity = static_cast<float>(msg->velocity[i] / (2.0 * M_PI));
                    }
                    // Effort (torque)
                    if (i < msg->effort.size())
                    {
                        _feedback.torque = static_cast<float>(msg->effort[i]);
                    }
                    _feedback.temperature = 25.0f; // Simulated temperature
                    _feedbackReceived = true;
                    break;
                }
            }
        }

    } // namespace Gazebo
} // namespace Drivers
