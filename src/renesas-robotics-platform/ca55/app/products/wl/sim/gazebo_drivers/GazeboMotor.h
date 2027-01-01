#ifndef DRIVERS_GAZEBO_GAZEBO_MOTOR_H
#define DRIVERS_GAZEBO_GAZEBO_MOTOR_H

#include "../../../src/app/drivers/inc/IMotor.h"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <mutex>
#include <atomic>
#include <string>

namespace Drivers
{
    namespace Gazebo
    {

        /**
         * @brief MotorType - Specifies whether motor is position or velocity controlled
         */
        enum class MotorType
        {
            POSITION, // Leg motors - position control via JointTrajectory
            VELOCITY  // Wheel motors - velocity control via Float64MultiArray
        };

        /**
         * @brief GazeboMotor - Adapter that implements IMotor interface for Gazebo simulation
         *
         * Publishes commands to ros2_control and subscribes to joint states for feedback
         */
        class GazeboMotor : public Interfaces::IMotor
        {
        public:
            /**
             * @brief Constructor
             * @param node ROS2 node
             * @param jointName Name of the joint in URDF
             * @param motorType Position or velocity motor
             * @param motorIndex Index in the command array (for wheel motors)
             */
            GazeboMotor(rclcpp::Node::SharedPtr node,
                        const std::string &jointName,
                        MotorType motorType,
                        int motorIndex = 0);

            ~GazeboMotor() override = default;

            void init() override;
            void enable() override;
            void disable() override;

            /**
             * @brief Send command to motor via ros2_control
             * @param cmd Command data (position/velocity/torque)
             */
            void sendCommand(const Core::Common::MitCommandData &cmd) override;

            /**
             * @brief Get feedback from joint state subscription
             * @param feedback [out] Current motor state
             * @return true if fresh data available
             */
            bool getFeedback(Core::Common::MitFeedbackData &feedback) override;

            void setZeroPosition() override;

            // Static setup for shared publishers (call once before creating motors)
            static void setupPublishers(rclcpp::Node::SharedPtr node,
                                        const std::string &legTrajTopic = "/leg_joint_position_controller/joint_trajectory",
                                        const std::string &wheelVelTopic = "/wheel_velocity_controller/commands",
                                        const std::string &jointStateTopic = "/joint_states");

        private:
            void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

            rclcpp::Node::SharedPtr _node;
            std::string _jointName;
            MotorType _motorType;
            int _motorIndex;
            bool _enabled{false};

            // Feedback data
            Core::Common::MitFeedbackData _feedback;
            std::mutex _feedbackMutex;
            std::atomic<bool> _feedbackReceived{false};

            // Shared publishers (static to avoid multiple publishers to same topic)
            static rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr _legTrajPub;
            static rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr _wheelVelPub;
            static rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr _jointStateSub;
            static std::mutex _pubMutex;

            // Wheel velocity command buffer (2 wheels)
            static std::array<float, 2> _wheelVelocities;
            static std::vector<std::string> _legJointNames;
            static std::array<float, 4> _legPositions; // 4 leg joints (Active only)
        };

    } // namespace Gazebo
} // namespace Drivers

#endif // DRIVERS_GAZEBO_GAZEBO_MOTOR_H
