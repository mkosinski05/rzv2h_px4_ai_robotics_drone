#include "GazeboImu.h"
#include <cmath>
#include <chrono>

namespace Drivers
{
    namespace Gazebo
    {

        GazeboImu::GazeboImu(rclcpp::Node::SharedPtr node, const std::string &topic)
            : _node(node), _topic(topic)
        {
            // Initialize data to zero
            std::memset(&_latestData, 0, sizeof(_latestData));
            _latestData.q0 = 1.0f; // Identity quaternion
        }

        bool GazeboImu::init()
        {
            if (!_node)
            {
                return false;
            }

            // Create subscription to IMU topic
            _subscription = _node->create_subscription<sensor_msgs::msg::Imu>(
                _topic, 10,
                std::bind(&GazeboImu::imuCallback, this, std::placeholders::_1));

            RCLCPP_INFO(_node->get_logger(), "GazeboImu: Subscribed to %s", _topic.c_str());
            return true;
        }

        bool GazeboImu::read(Core::Common::ImuData &data)
        {
            std::lock_guard<std::mutex> lock(_dataMutex);

            if (!_dataReceived)
            {
                return false;
            }

            // Check for data staleness (100ms timeout)
            auto now = std::chrono::steady_clock::now().time_since_epoch().count();
            if ((now - _lastUpdateTime) > 100000000)
            { // 100ms in nanoseconds
                return false;
            }

            data = _latestData;
            return true;
        }

        void GazeboImu::calibrateGyro()
        {
            // No-op for simulation - Gazebo IMU doesn't need calibration
            if (_node)
            {
                RCLCPP_INFO(_node->get_logger(), "GazeboImu: Gyro calibration skipped (simulation)");
            }
        }

        void GazeboImu::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(_dataMutex);

            // Copy accelerometer data (m/s²)
            _latestData.accel[0] = static_cast<float>(msg->linear_acceleration.x);
            _latestData.accel[1] = static_cast<float>(msg->linear_acceleration.y);
            _latestData.accel[2] = static_cast<float>(msg->linear_acceleration.z);

            // Copy gyroscope data (rad/s)
            _latestData.gyro[0] = static_cast<float>(msg->angular_velocity.x);
            _latestData.gyro[1] = static_cast<float>(msg->angular_velocity.y);
            _latestData.gyro[2] = static_cast<float>(msg->angular_velocity.z);

            // Copy quaternion
            _latestData.q0 = static_cast<float>(msg->orientation.w);
            _latestData.q1 = static_cast<float>(msg->orientation.x);
            _latestData.q2 = static_cast<float>(msg->orientation.y);
            _latestData.q3 = static_cast<float>(msg->orientation.z);

            _dataReceived = true;
            _lastUpdateTime = std::chrono::steady_clock::now().time_since_epoch().count();
        }

        void GazeboImu::quaternionToEuler(float qx, float qy, float qz, float qw,
                                          float &roll, float &pitch, float &yaw)
        {
            // Roll (x-axis rotation)
            float sinr_cosp = 2.0f * (qw * qx + qy * qz);
            float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
            roll = std::atan2(sinr_cosp, cosr_cosp);

            // Pitch (y-axis rotation)
            float sinp = 2.0f * (qw * qy - qz * qx);
            if (std::fabs(sinp) >= 1.0f)
            {
                pitch = std::copysign(M_PI / 2.0f, sinp);
            }
            else
            {
                pitch = std::asin(sinp);
            }

            // Yaw (z-axis rotation)
            float siny_cosp = 2.0f * (qw * qz + qx * qy);
            float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
            yaw = std::atan2(siny_cosp, cosy_cosp);
        }

    } // namespace Gazebo
} // namespace Drivers
