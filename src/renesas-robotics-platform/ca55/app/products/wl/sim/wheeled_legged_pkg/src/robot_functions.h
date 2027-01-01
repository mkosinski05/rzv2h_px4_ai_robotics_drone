#ifndef ROBOT_FUNCTIONS_H
#define ROBOT_FUNCTIONS_H

#include <vector>
#include <string>
#include <cstdint>
#include "robot_structs.h"


#define Joint_Start_Angle    96.25619525f
#define Motor_KP 1.0f   // 0~500
#define Motor_KD 0.5f   // 0~5



// Global variable declarations (defined in cpp)
extern ROS_body_t ROS_body;
extern int Serial_update_flag;
extern TX_MIT_Data_t TX_MIT_Data;//

void TxdMitData_init(void);
void printMITFeedbackData(const ROS_body_t& ros_body);
void printMitTxdData(const TX_MIT_Data_t& TX_Data);

void printRobotStatus(const ROS_body_t& ros_body);

// CRC16 Checksum function
uint16_t crc16(const uint8_t* data, uint32_t length);

float degrees_to_radians(float degrees);
float radians_to_degrees(float radians) ;

// Struct and byte array conversion
size_t TXD_structToArr(const ComWheelLegged_t& structData, uint8_t* array, size_t arraySize);
size_t TXD_joint_structToArr(const TX_MIT_Data_t& structData, uint8_t* array, size_t arraySize);

size_t structToArr(const ROS_body_t& structData, uint8_t* array, size_t arraySize);
size_t arrToStruct(const uint8_t* array, size_t arraySize, ROS_body_t& structData);

// Data printing functions
void printMilemeterData(const milemeter_t& milemeter);
void printImuData(const ImuData_t& imu);

// Serial port related functions
std::vector<std::string> listSerialPorts();
int openSerialPort(const std::string &port, speed_t baudRate);
std::vector<uint8_t> hexSend(const std::string &hexStr);
void displaySerialMenu(const std::vector<std::string>& ports);

// Odometry functions
void update_odom(float dt);
void TransAngleInPI(float angle,float& out_angle);

// Time and data reception functions
unsigned long millis();
void SERIAL_RXT(int serialFd);

#endif // ROBOT_FUNCTIONS_H
