#ifndef WHEELTEC_ROBOT_H
#define WHEELTEC_ROBOT_H

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <serial/serial.h>
#include <cstring>

#define FRAME_HEADER 0x7B
#define FRAME_TAIL   0x7D
#define RECEIVE_DATA_SIZE 24
#define SEND_DATA_CHECK 1
#define READ_DATA_CHECK 0

#define ACCEl_RATIO     16384.0f
#define GYROSCOPE_RATIO 0.002617993878f

// 下发数据包 11字节
typedef struct
{
  uint8_t tx[11];
}Send_Data_TypeDef;

// 上行数据包 24字节
typedef struct
{
  uint8_t rx[24];
  uint8_t Frame_Header;
  uint8_t Frame_Tail;
}Receive_Data_TypeDef;

// IMU原始数据结构体
typedef struct
{
  short accele_x_data;
  short accele_y_data;
  short accele_z_data;
  short gyros_x_data;
  short gyros_y_data;
  short gyros_z_data;
}Mpu6050_Data_TypeDef;

// 机器人位置速度
typedef struct
{
  float X;
  float Y;
  float Z;
}Robot_Pos_Vel_TypeDef;

#endif

