#include <iostream>
#include <vector>
#include <string>
#include <cstring>
#include <unistd.h>          // Ensure this header is included for close()
#include <fcntl.h>
#include <termios.h>
#include <dirent.h>
#include <sys/ioctl.h>
#include <chrono>            // Ensure this header is included
#include <thread>            // Ensure this header is included
#include <cctype>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include "robot_functions.h"

// Global variable definitions
ROS_body_t ROS_body;
ROS_body_t1 ROS_body1;

TX_MIT_Data_t TX_MIT_Data;//

int Serial_update_flag = 0;
int Serial_update_flag1 = 0;

unsigned long RX_error = 0;
unsigned int RX_error_hz = 0;

void TxdMitData_init(void)
{
    const size_t dataSize = sizeof(TX_MIT_Data_t);
    TX_MIT_Data.header1 = 123;
    TX_MIT_Data.header1 = 45;
    TX_MIT_Data.length = dataSize;

    for (int i = 0; i < 4; i++)
    {
        TX_MIT_Data.MIT_Command_Data[i].kp = Motor_KP;
        TX_MIT_Data.MIT_Command_Data[i].kd = Motor_KD;
        TX_MIT_Data.MIT_Command_Data[i].position = Joint_Start_Angle;
        TX_MIT_Data.MIT_Command_Data[i].velocity = 0;
        TX_MIT_Data.MIT_Command_Data[i].effort = 0;
    }
    TX_MIT_Data.MIT_Command_Data[MotorID::LEFT_WHEEL].kp = 0;
    TX_MIT_Data.MIT_Command_Data[MotorID::LEFT_WHEEL].kd = 0;
    TX_MIT_Data.MIT_Command_Data[MotorID::LEFT_WHEEL].effort = 0;

    TX_MIT_Data.MIT_Command_Data[MotorID::RIGHT_WHEEL].kp = 0;
    TX_MIT_Data.MIT_Command_Data[MotorID::RIGHT_WHEEL].kd = 0;
    TX_MIT_Data.MIT_Command_Data[MotorID::RIGHT_WHEEL].effort = 0;

}


/**
 * @brief Convert degrees to radians
 * @param degrees Angle value (unit: degrees)
 * @return Corresponding radian value (unit: radians)
 * @note Formula: radian = degree * PI / 180
 */
float degrees_to_radians(float degrees) 

{
    return degrees * M_PI / 180.0;
}


/**
 * @brief Convert radians to degrees
 * @param radians Radian value (unit: radians)
 * @return Corresponding degree value (unit: degrees)
 * @note Formula: degree = radian * 180 / PI
 */
float radians_to_degrees(float radians) 
{
    return radians * 180.0 / M_PI;
}

/**
 * @brief CRC16 checksum function (commonly used in Modbus protocol)
 */
uint16_t crc16(const uint8_t* data, uint32_t length) 
{
    uint16_t crc = 0xFFFF;  // Initial value
    for (uint32_t i = 0; i < length; i++) {
        crc ^= data[i];       // XOR with current byte
        
        // Bitwise processing
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001) { // Lowest bit is 1
                crc >>= 1;
                crc ^= 0xA001;  // Polynomial reversal value (0x8005)
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief Copy struct data to byte array
 */
size_t structToArr(const ROS_body_t& structData, uint8_t* array, size_t arraySize) {
    const size_t structSize = sizeof(ROS_body_t);
    
    // Safety check: array is not null and size is sufficient
    if (array == nullptr || arraySize < structSize) {
        return 0;
    }
    
    // Memory copy (replaces loop, more efficient)
    memcpy(array, &structData, structSize);
    return structSize;
}

/**
 * @brief Copy struct data to byte array
 */
size_t TXD_structToArr(const ComWheelLegged_t& structData, uint8_t* array, size_t arraySize) {
   
    const size_t structSize = sizeof(ComWheelLegged_t);
    
    // Safety check: array is not null and size is sufficient
    if (array == nullptr || arraySize < structSize) {
        return 0;
    }
    
    // Memory copy (replaces loop, more efficient)
    memcpy(array, &structData, structSize);
    return structSize;
}


size_t TXD_joint_structToArr(const TX_MIT_Data_t& structData, uint8_t* array, size_t arraySize) {
   
    const size_t structSize = sizeof(TX_MIT_Data_t);
    
    // Safety check: array is not null and size is sufficient
    if (array == nullptr || arraySize < structSize) {
        return 0;
    }
    
    // Memory copy (replaces loop, more efficient)
    memcpy(array, &structData, structSize);
    return structSize;
}



/**
 * @brief Copy byte array data to struct
 */
size_t arrToStruct(const uint8_t* array, size_t arraySize, ROS_body_t& structData) {
    const size_t structSize = sizeof(ROS_body_t);
    
    // Safety check: array is not null and size is sufficient
    if (array == nullptr || arraySize < structSize) {
        return 0;
    }
    
    // Memory copy
    memcpy(&structData, array, structSize);
    return structSize;
}

size_t arrToStruct1(const uint8_t* array, size_t arraySize, ROS_body_t1& structData) {
    const size_t structSize = sizeof(ROS_body_t1);
    
    // Safety check: array is not null and size is sufficient
    if (array == nullptr || arraySize < structSize) {
        return 0;
    }
    
    // Memory copy
    memcpy(&structData, array, structSize);
    return structSize;
}

void printRobotStatus(const ROS_body_t& ros_body)
{
    std::cout << std::fixed << std::setprecision(5);
    std::cout << "Robot Status:\n";

    std::cout << "    Power On: " << ros_body.Status.status.bits.switched_on << "\n";
    std::cout << "    Work Mode: " << ros_body.Status.status.bits.model << "\n";


}


void printMITFeedbackData(const ROS_body_t& ros_body)
{
    std::cout << std::fixed << std::setprecision(5);
    std::cout << "Motor Feedback Data:\n";
    
    for (int i = 0; i < 6; ++i)
    {
        std::cout << "  Motor " << i+1 << ":\n";
        std::cout << "    Position: " << ros_body.MIT_Feedback_Data[i].position << "\n";
        std::cout << "    Velocity: " << ros_body.MIT_Feedback_Data[i].velocity << "\n";
        std::cout << "    Torque: " << ros_body.MIT_Feedback_Data[i].torque << "\n";
        std::cout << "    Temp: " << ros_body.MIT_Feedback_Data[i].Temp << "\n";
    }
}


void printMitTxdData(const TX_MIT_Data_t& TX_Data)
{
    std::cout << std::fixed << std::setprecision(5);
    std::cout << "Motor Feedback Data:\n";
    
    for (int i = 0; i < 6; ++i)
    {
        std::cout << "  Motor " << i+1 << ":\n";
        std::cout << "    Position: " << TX_Data.MIT_Command_Data[i].position << "\n";
        std::cout << "    Velocity: " << TX_Data.MIT_Command_Data[i].velocity << "\n";
        std::cout << "    Torque: " << TX_Data.MIT_Command_Data[i].effort << "\n";
        std::cout << "    kp: " << TX_Data.MIT_Command_Data[i].kp << "\n";
        std::cout << "    kd: " << TX_Data.MIT_Command_Data[i].kd << "\n";
    }
}



void printSbusData(const ROS_body_t& ros_body)
{
    std::cout << std::fixed << std::setprecision(5);
    std::cout << "RC Channel Data:\n";
    
    for (int i = 0; i < 10; ++i)
    {
        std::cout << "  Channel " << i+1 << ":";
        std::cout << ros_body.SBUS_Channels_Data[i] << "\n";
    }
}



/**
 * @brief Print odometry data
 */
void printMilemeterData(const milemeter_t& milemeter) 
{
    std::cout << std::fixed << std::setprecision(5);
    std::cout << "Odometry Data:\n";
    std::cout << "  Left Wheel Speed: " << milemeter.LeftWheelSpeed << " m/s\n";
    std::cout << "  Right Wheel Speed: " << milemeter.RightWheelSpeed << " m/s\n";
    std::cout << "  Forward Speed: " << milemeter.Speed << " m/s\n";
    std::cout << "  Angular Velocity: " << milemeter.AngularVelocity << " rad/s\n";
}

/**
 * @brief Print IMU sensor data
 */
void printImuData(const ImuData_t& imu) 
{
    std::cout << std::fixed << std::setprecision(5);
    std::cout << "IMU Data:\n";
    std::cout << "  Accel: [" 
              << imu.accel[0] << ", " 
              << imu.accel[1] << ", " 
              << imu.accel[2] << "] m/s²\n";
    std::cout << "  Gyro: [" 
              << imu.gyro[0] << ", " 
              << imu.gyro[1] << ", " 
              << imu.gyro[2] << "] rad/s\n";
    std::cout << "  Quaternion: [" 
              << imu.q0 << ", " 
              << imu.q1 << ", " 
              << imu.q2 << ", " 
              << imu.q3 << "] \n";   
    
    // Calculate Euler angles (from quaternion)
    float roll = atan2(2*(imu.q0*imu.q1 + imu.q2*imu.q3), 1 - 2*(imu.q1*imu.q1 + imu.q2*imu.q2));
    float pitch = asin(2*(imu.q0*imu.q2 - imu.q3*imu.q1));
    float yaw = atan2(2*(imu.q0*imu.q3 + imu.q1*imu.q2), 1 - 2*(imu.q2*imu.q2 + imu.q3*imu.q3));
    
    std::cout << "  Attitude (Euler):\n";
    std::cout << "  Roll: " << roll * 180/M_PI << "°\n";
    std::cout << "  Pitch: " << pitch * 180/M_PI << "°\n";
    std::cout << "  Yaw: " << yaw * 180/M_PI << "°\n";
}

/**
 * @brief Enumerate available serial ports in the system
 */
std::vector<std::string> listSerialPorts() {
    std::vector<std::string> ports;
    
    DIR* dir = opendir("/dev");
    if (!dir) return ports;

    dirent* entry;
    while ((entry = readdir(dir)) != nullptr) {
        std::string name = entry->d_name;
        
        // Identify common serial port naming patterns
        if (name.substr(0, 6) == "ttyUSB" || 
            name.substr(0, 6) == "ttyACM" ||
            name.substr(0, 4) == "ttyS"  ||
            name.substr(0, 6) == "ttyAMA") {
            ports.push_back("/dev/" + name);
        }
    }
    closedir(dir);
    return ports;
}

/**
 * @brief Open and configure serial port
 */
int openSerialPort(const std::string &port, speed_t baudRate) {
    // Open serial device (read/write, no controlling terminal)
    int fd = open(port.c_str(), O_RDWR | O_NOCTTY);
    if (fd == -1) {
        perror("Unable to open serial port");
        return -1;
    }

    // Get current serial configuration
    struct termios tty;
    if (tcgetattr(fd, &tty) == -1) {
        perror("Failed to get serial attributes");
        close(fd);
        return -1;
    }

    // Set baud rate
    cfsetospeed(&tty, baudRate);
    cfsetispeed(&tty, baudRate);

    // Configure data format: 8 data bits, no parity, 1 stop bit
    tty.c_cflag &= ~PARENB;    // No parity
    tty.c_cflag &= ~CSTOPB;    // 1 stop bit
    tty.c_cflag &= ~CSIZE;     // Clear size bits
    tty.c_cflag |= CS8;        // 8 data bits

    // Disable hardware flow control, enable receiver
    tty.c_cflag &= ~CRTSCTS;   // Disable hardware flow control
    tty.c_cflag |= (CLOCAL | CREAD);  // Enable receiver, ignore modem control lines

    // Disable canonical mode and echo
    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);

    // Disable software flow control and special character processing
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | 
                     INLCR | IGNCR | ICRNL | IXON);
    tty.c_oflag &= ~OPOST;     // Disable output processing
    tty.c_oflag &= ~ONLCR;     // Disable newline translation

    // Set timeout: 1 second timeout, min read 0 bytes
    tty.c_cc[VTIME] = 10;      // 10*100ms = 1 second
    tty.c_cc[VMIN] = 0;

    // Apply configuration
    if (tcsetattr(fd, TCSANOW, &tty) == -1) {
        perror("Failed to set serial attributes");
        close(fd);
        return -1;
    }

    return fd;
}

/**
 * @brief Hex string to byte array
 */
std::vector<uint8_t> hexSend(const std::string &hexStr) {
    std::vector<uint8_t> bytes;
    
    for (size_t i = 0; i < hexStr.length(); i += 2) {
        std::string byteString = hexStr.substr(i, 2);
        uint8_t byte = (uint8_t)strtol(byteString.c_str(), nullptr, 16);
        bytes.push_back(byte);
    }
    return bytes;
}

/**
 * @brief Display serial selection menu
 */
void displaySerialMenu(const std::vector<std::string>& ports) {
    std::cout << "\n===== Serial Selection Menu =====" << std::endl;
    for (size_t i = 0; i < ports.size(); ++i) {
        std::cout << "  [" << i + 1 << "] " << ports[i] << std::endl;
    }
    std::cout << "  [R] Rescan" << std::endl;
    std::cout << "  [Q] Quit" << std::endl;
    std::cout << "=========================" << std::endl;
    std::cout << "Select serial port (1-" << ports.size() << "): ";
}

/**
 * @brief Get current timestamp (milliseconds)
 */
unsigned long millis() {
    using namespace std::chrono;
    static const auto start = steady_clock::now();
    return duration_cast<milliseconds>(steady_clock::now() - start).count();
}


void RxtErrorHz(void)
{
    static unsigned long ms = millis();

    unsigned long tt = millis() - ms;
    if(tt>1000)
    {
        ms = millis();   
        RX_error_hz = RX_error;
        RX_error = 0;
    }
}



/**
 * @brief Read and parse serial data
 */
void SERIAL_RXT(int serialFd) 
{
    //static unsigned long ms = millis();
    //static unsigned long ms1 = millis();
    static unsigned char count = 0;       // Receive byte count
    static unsigned char recstatu = 0;    // Receive status flag
    const size_t dataSize = sizeof(ROS_body_t);
    const size_t dataSize1 = sizeof(ROS_body_t1);
    static uint8_t dataArray[dataSize];   // Receive data buffer
    uint16_t crc = 0;

    // Check if data is available
    int bytesAvailable;
    ioctl(serialFd, FIONREAD, &bytesAvailable);
    RxtErrorHz();
    while (bytesAvailable > 0) 
    {
        uint8_t dat;
        ssize_t bytesRead = read(serialFd, &dat, 1);
        if (bytesRead != 1) {
            perror("Failed to read from serial");
            break;
        }
        bytesAvailable--;

        // Save current cout state
        std::ios_base::fmtflags old_flags = std::cout.flags();
        std::streamsize old_precision = std::cout.precision();
  
        
        // Frame header detection and data reception logic
        if ((count == 0) && (dat == 0x7B)) { // Header 1 detection
            dataArray[count] = dat;
            count = 1;
        }
        else if ((count == 1) && (dat == 0x2D)) { // Header 2 detection
            dataArray[count] = dat;
            recstatu = 1;  // Mark header detected
            count = 2;
        }
        else if (recstatu == 1) { // Receive body
            dataArray[count] = dat;
            count++;
            
            // Check if full frame received (based on length field)
            if (count >= dataArray[2]) 
            {
                if(dataArray[2]==dataSize)
                {
                    // Calculate CRC (excluding CRC field)
                    crc = crc16(dataArray, dataSize - 2);
                    
                    ROS_body_t restoredStruct;
                    size_t copied = arrToStruct(dataArray, dataSize, restoredStruct);
                    //std::cout  << " copied:" << static_cast<unsigned int>(copied) << "\n";

                    if (copied == dataArray[2]) 
                    {
                        if (crc == restoredStruct.crc) // CRC Pass
                        { 
                            //unsigned long tt = millis() - ms;
                            //ms = millis();
                            if(Serial_update_flag==0)
                            {
                                ROS_body = restoredStruct;
                                Serial_update_flag = 1;

                            }

                            
                            // Print parsed data
                            //printRobotStatus(ROS_body);
                            //printMilemeterData(ROS_body.milemeter);
                            //printMITFeedbackData(ROS_body);
                            //printSbusData(ROS_body);
                            //printImuData(ROS_body.ImuData);
                            //std::cout << "Interval: " << std::dec << tt << " ms" << std::endl;
                            //std::cout << "RX_error: " << std::dec << RX_error << " " << std::endl;
                            //std::cout << "RX_error_hz: " << std::dec << RX_error_hz << " hz" << std::endl;
                    
                        }
                        else 
                        { // CRC Fail

                            RX_error++;
/*

                            for (int i = 0; i < dataArray[2]; i++)
                            {
                                std::cout << " i:" << static_cast<unsigned int>(i) << " dataArray[]:" << static_cast<unsigned int>(dataArray[i]) << "\n";

                            }
                  

                            // Print hex (with format control)
                            std::cout << "ROS CRC (Hex): 0x" 
                                    << std::hex                  
                                    << std::setw(4)              
                                    << std::setfill('0')         
                                    << std::uppercase            
                                    << static_cast<unsigned int>(ROS_body.crc)  
                                    << std::dec                  
                                    << std::endl;

*/                            


                        }
                    } 
                    else 
                    { // Conversion failed
                        std::cout << "Array to struct conversion failed!" << std::endl;
                    }


                }
                else if(dataArray[2]==dataSize1)
                {

                    // Calculate CRC
                    crc = crc16(dataArray, dataSize1 - 2);
                    
                    ROS_body_t1 restoredStruct1;
                    size_t copied1 = arrToStruct1(dataArray, dataSize1, restoredStruct1);
                    //std::cout  << " copied1:" << static_cast<unsigned int>(copied1) << "\n";

                    if (copied1 == dataArray[2]) 
                    {
                        if (crc == restoredStruct1.crc) // CRC Pass
                        { 
                            //unsigned long tt = millis() - ms1;
                            //ms1 = millis();
                            if(Serial_update_flag==0)
                            {
                                ROS_body1 = restoredStruct1;
                                Serial_update_flag = 1;

                            }

                            
                            // Print parsed data
                            //printMilemeterData(ROS_body.milemeter);
                            //printImuData(ROS_body.ImuData);
                            //std::cout << "Interval 1: " << std::dec << tt << " ms" << std::endl;
                    
                        }
                        else 
                        { // CRC Fail
                            for (int i = 0; i < dataArray[2]; i++)
                            {
                                std::cout << " 1i:" << static_cast<unsigned int>(i) << " 1dataArray[]:" << static_cast<unsigned int>(dataArray[i]) << "\n";

                            }


                            // Print Hex
                            std::cout << "1ROS CRC (Hex): 0x" 
                                    << std::hex                  
                                    << std::setw(4)              
                                    << std::setfill('0')         
                                    << std::uppercase            
                                    << static_cast<unsigned int>(ROS_body1.crc)  
                                    << std::dec                  
                                    << std::endl;
                        }
                    } 
                    else 
                    { // Concersion failed
                        std::cout << "1 Array to struct conversion failed!" << std::endl;
                    }

                }
                else
                {
                    std::cout << "Receive data length error\n";

                }

                // Reset receive status
                memset(dataArray, 0, dataSize);
                recstatu = 0;
                count = 0;
            }
        }
        else { // Invalid data, reset
            memset(dataArray, 0, dataSize);
            recstatu = 0;
            count = 0;
        }

        // Restore cout state
        std::cout.flags(old_flags);
        std::cout.precision(old_precision);
    }
}
