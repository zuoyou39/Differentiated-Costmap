#ifndef QUATERNION_SOLUTION_H
#define QUATERNION_SOLUTION_H

#include "sensor_msgs/msg/imu.hpp"

#define SAMPLING_FREQ 20.0f

float InvSqrt(float number);
void Quaternion_Solution(float gx, float gy, float gz, float ax, float ay, float az, sensor_msgs::msg::Imu &imu_msg);

#endif

