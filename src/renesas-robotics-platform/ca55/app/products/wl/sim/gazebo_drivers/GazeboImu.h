#ifndef DRIVERS_GAZEBO_GAZEBO_IMU_H
#define DRIVERS_GAZEBO_GAZEBO_IMU_H

#include "../../../src/app/drivers/inc/IImu.h"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <mutex>
#include <atomic>

namespace Drivers
{
    namespace Gazebo
    {

        /**
         * @brief GazeboImu - Adapter that implements IImu interface for Gazebo simulation
         *
         * Subscribes to /imu/data ROS2 topic and provides IMU data to ControlTask
         */
        class GazeboImu : public Interfaces::IImu
        {
        public:
            /**
             * @brief Constructor
             * @param node ROS2 node for creating subscription
             * @param topic IMU topic name (default: /imu/data)
             */
            GazeboImu(rclcpp::Node::SharedPtr node, const std::string &topic = "/imu/data");

            ~GazeboImu() override = default;

            /**
             * @brief Initialize the IMU (subscribe to topic)
             * @return true if successful
             */
            bool init() override;

            /**
             * @brief Read latest IMU data from Gazebo
             * @param data [out] Structure to hold accel/gyro data
             * @return true if fresh data available
             */
            bool read(Core::Common::ImuData &data) override;

            /**
             * @brief Calibrate gyroscope (no-op for simulation)
             */
            void calibrateGyro() override;

        private:
            void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

            // Convert quaternion to Euler angles
            void quaternionToEuler(float qx, float qy, float qz, float qw,
                                   float &roll, float &pitch, float &yaw);

            rclcpp::Node::SharedPtr _node;
            std::string _topic;
            rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr _subscription;

            Core::Common::ImuData _latestData;
            std::mutex _dataMutex;
            std::atomic<bool> _dataReceived{false};
            std::atomic<uint64_t> _lastUpdateTime{0};
        };

    } // namespace Gazebo
} // namespace Drivers

#endif // DRIVERS_GAZEBO_GAZEBO_IMU_H
