#ifndef ROBOT_STRUCTS_H
#define ROBOT_STRUCTS_H

#include <cstdint> // For standard integer types

/**
 * @brief Wheel-legged robot motor ID enumeration
 * Contains left/right front/rear motors and left/right wheel motors (adapting to different chassis structures)
 */
enum MotorID : uint8_t  
{
    LEFT_FRONT = 0,    // Body left front motor
    LEFT_REAR = 1,     // Body left rear motor
    RIGHT_FRONT = 2,   // Body right front motor
    RIGHT_REAR = 3,    // Body right rear motor
    LEFT_WHEEL = 4,    // Left wheel motor
    RIGHT_WHEEL = 5,   // Right wheel motor

    TOTAL_COUNT        // Total motor count (used for array sizing, iteration, etc.)
};



// Odometry data structure
typedef struct {
    double  x;     
    double  y;    
    float angle;             
    float linear_speed;  // Linear speed (m/s)
    float angle_speed;   // Angular speed (rad/s)
} odom_t;



struct RobotStatus {
    // Status code union
    union {
        uint16_t status_code;  // 16-bit status code overall
        struct {
            uint16_t switched_on : 1;           // Robot power status (1=On, 0=Off)
            uint16_t model : 1;                 // Robot control mode (1=Motor control mode, 0=Chassis control mode)
            uint16_t PADDING : 14;              // Reserved bits (must be 0)
        } bits;
    } status;
};




// ==================== New Struct Definitions ====================
#pragma pack(push, 1)  // Ensure 1-byte alignment to avoid padding bytes


// ROS communication data structure
typedef struct {
    uint8_t header1;          // Header 1 (123)
    uint8_t header2;          // Header 2 (45)
    uint16_t length;          // Struct length
    float linear_velocity;
    float angle_velocity;
    float leg_length;
    float pitch_angle;
    float roll_angle;
    uint16_t set;             // Settings
    uint8_t count;
    uint16_t crc;             // CRC16 Checksum
    
} ComWheelLegged_t;


// Odometry data structure
typedef struct {
    float LeftWheelSpeed;     // Left wheel speed (m/s)
    float RightWheelSpeed;    // Right wheel speed (m/s)
    float Speed;              // Linear speed (m/s)
    float AngularVelocity;    // Angular velocity (rad/s)
} milemeter_t;

// IMU sensor data structure
typedef struct {
    float accel[3];           // Accelerometer data [x, y, z] (m/s²)
    float gyro[3];            // Gyroscope data [x, y, z] (rad/s)
    float q0 = 1.0f;          // Quaternion component
    float q1 = 0.0f;          // Quaternion component
    float q2 = 0.0f;          // Quaternion component
    float q3 = 0.0f;          // Quaternion component
} ImuData_t;

// Motor control parameters
typedef struct {
    float position; // Position command
    float velocity; // Velocity command
    float kp;       // Proportional gain
    float kd;       // Derivative gain
    float effort;   // Feedforward torque
} MIT_Command_Data_t;


typedef struct {
    uint8_t header1;          // Header 1 (123)
    uint8_t header2;          // Header 2 (45)
    uint16_t length;          // Packet length
    MIT_Command_Data_t MIT_Command_Data[6];
    uint16_t count;           // Counter
    uint16_t crc;             // CRC16 Checksum    
} TX_MIT_Data_t;


typedef struct {
    float position; // Motor position info
    float velocity; // Motor velocity info
    float torque;   // Torque
    float Temp;     // Feedback temperature
} MIT_Feedback_Data_t;


// ROS communication data structure
typedef struct {
    uint8_t header1;          // Header 1 (123)
    uint8_t header2;          // Header 2 (45)
    uint16_t length;          // Packet length
    milemeter_t milemeter;    // Odometry data
    ImuData_t ImuData;        // IMU data
    MIT_Feedback_Data_t MIT_Feedback_Data[6]; // Motor feedback
    int16_t SBUS_Channels_Data[10];
    RobotStatus Status;       // Status flags
    uint16_t count;           // Counter
    uint16_t crc;             // CRC16 Checksum
} ROS_body_t;


// ROS communication data structure
typedef struct {
    uint8_t header1;          // Header 1 (123)
    uint8_t header2;          // Header 2 (45)
    uint16_t length;          // Packet length
    MIT_Feedback_Data_t MIT_Feedback_Data[6]; // Motor feedback
    int16_t SBUS_Channels_Data[10];
    uint16_t count;           // Counter
    uint16_t crc;             // CRC16 Checksum
} ROS_body_t1;


#pragma pack(pop)  // Restore default alignment



#endif // ROBOT_STRUCTS_H
