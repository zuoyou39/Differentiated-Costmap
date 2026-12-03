#include "wheeltec_robot.h"
#include "Quaternion_Solution.h"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>



using namespace std::chrono_literals;

class WheeltecRobot : public rclcpp::Node
{
public:
  WheeltecRobot() : Node("wheeltec_robot")
  {
    // 参数声明
    this->declare_parameter<std::string>("usart_port_name", "/dev/ttyUSB1");
    this->declare_parameter<int>("serial_baud_rate", 115200);
    // 默认仍叫 odom_combined；启用 EKF 时 launch 设 publish_odom_tf:=false，由 EKF 发 TF
    this->declare_parameter<std::string>("odom_frame_id", "odom_combined");
    this->declare_parameter<std::string>("robot_frame_id", "base_footprint");
    this->declare_parameter<std::string>("gyro_frame_id", "gyro_link");
    this->declare_parameter<bool>("publish_odom_tf", true);

    this->get_parameter("usart_port_name", usart_port_name_);
    this->get_parameter("serial_baud_rate", serial_baud_rate_);
    this->get_parameter("odom_frame_id", odom_frame_id_);
    this->get_parameter("robot_frame_id", robot_frame_id_);
    this->get_parameter("gyro_frame_id", gyro_frame_id_);
    this->get_parameter("publish_odom_tf", publish_odom_tf_);

    // 发布器
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 50);
    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu", 20);
    voltage_pub_ = this->create_publisher<std_msgs::msg::Float32>("PowerVoltage", 10);

    // 订阅cmd_vel
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel",
      100,
      std::bind(&WheeltecRobot::Cmd_Vel_Callback, this, std::placeholders::_1)
    );

    // 串口初始化
    bool serial_ok = false;	//修改
    try
    {
      Stm32_Serial_.setPort(usart_port_name_);
      Stm32_Serial_.setBaudrate(serial_baud_rate_);
      serial::Timeout to = serial::Timeout::simpleTimeout(2000);
      Stm32_Serial_.setTimeout(to);
      Stm32_Serial_.open();
      serial_ok = true; 	//修改
    }
    catch (serial::IOException &e)
    {
      RCLCPP_ERROR(this->get_logger(), "wheeltec_robot cannot open serial port!");
    }
    if (Stm32_Serial_.isOpen())
    {
      RCLCPP_INFO(this->get_logger(), "wheeltec serial port opened");
      _Last_Time = this->get_clock()->now(); // 初始化时间戳
    }
    
    
    // 新增：TF广播器初始化
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    // ========= 只有串口打开成功，才创建定时器 =========
    if(serial_ok)
    {
    	// 定时器 20Hz，和原采样频率保持一致
    	timer_ = this->create_wall_timer(50ms, std::bind(&WheeltecRobot::Control, this));
    }
    RCLCPP_INFO(this->get_logger(), "Wheeltec robot node started");
  }

  ~WheeltecRobot()
  {
    // 退出前发送停止指令
    Send_Data_TypeDef stop_msg;
    stop_msg.tx[0] = FRAME_HEADER;
    stop_msg.tx[1] = 0;
    stop_msg.tx[2] = 0;
    stop_msg.tx[3] = 0;
    stop_msg.tx[4] = 0;
    stop_msg.tx[5] = 0;
    stop_msg.tx[6] = 0;
    stop_msg.tx[7] = 0;
    stop_msg.tx[8] = 0;
    stop_msg.tx[9] = Check_Sum(9, SEND_DATA_CHECK, stop_msg.tx);
    stop_msg.tx[10] = FRAME_TAIL;
    try
    {
      Stm32_Serial_.write(stop_msg.tx, sizeof(stop_msg.tx));
    }
    catch (serial::IOException &e)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to send stop cmd");
    }
    Stm32_Serial_.close();
    RCLCPP_INFO(this->get_logger(), "Shutting down wheeltec robot");
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr voltage_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  // ==========新增TF广播器==========
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  serial::Serial Stm32_Serial_;
  std::string usart_port_name_;
  int serial_baud_rate_;
  std::string odom_frame_id_, robot_frame_id_, gyro_frame_id_;
  bool publish_odom_tf_{true};

  Send_Data_TypeDef Send_Data_;
  Receive_Data_TypeDef Receive_Data_;
  Mpu6050_Data_TypeDef Mpu6050_Data_;
  Robot_Pos_Vel_TypeDef Robot_Pos_{}, Robot_Vel_{};
  sensor_msgs::msg::Imu Mpu6050_;

  rclcpp::Time _Last_Time;
  float Power_voltage_{0.0f};
  static float Count_Voltage_Pub;

  // BCC异或校验
  unsigned char Check_Sum(unsigned char Count_Number, unsigned char mode, uint8_t *buf)
  {
    unsigned char check_sum = 0, k;
    for (k = 0; k < Count_Number; k++)
    {
      check_sum = check_sum ^ buf[k];
    }
    return check_sum;
  }

  short IMU_Trans(uint8_t Data_High, uint8_t Data_Low)
  {
    short transition_16;
    transition_16 = 0;
    transition_16 |= Data_High << 8;
    transition_16 |= Data_Low;
    return transition_16;
  }

  float Odom_Trans(uint8_t Data_High, uint8_t Data_Low)
  {
    short transition_16 = 0;
    transition_16 |= Data_High << 8;
    transition_16 |= Data_Low;
    float data_return = (transition_16 / 1000.0f) + (transition_16 % 1000) * 0.001f;
    return data_return;
  }

  // cmd_vel回调，打包下发速度帧
  void Cmd_Vel_Callback(const geometry_msgs::msg::Twist::SharedPtr twist_aux)
  {
    short transition;
    Send_Data_.tx[0] = FRAME_HEADER;
    Send_Data_.tx[1] = 0;
    Send_Data_.tx[2] = 0;

    // 极性正确后不下发取反；与 MCU 前进方向一致
    transition = static_cast<short>(twist_aux->linear.x * 1000);
    Send_Data_.tx[3] = transition >> 8;
    Send_Data_.tx[4] = transition;

    transition = twist_aux->linear.y * 1000;
    Send_Data_.tx[5] = transition >> 8;
    Send_Data_.tx[6] = transition;

    transition = twist_aux->angular.z * 1000;
    Send_Data_.tx[7] = transition >> 8;
    Send_Data_.tx[8] = transition;

    Send_Data_.tx[9] = Check_Sum(9, SEND_DATA_CHECK, Send_Data_.tx);
    Send_Data_.tx[10] = FRAME_TAIL;

    try
    {
      Stm32_Serial_.write(Send_Data_.tx, sizeof(Send_Data_.tx));
    }
    catch (serial::IOException &e)
    {
      RCLCPP_ERROR(this->get_logger(), "Unable to send data through serial port");
    }
  }

  void Publish_ImuSensor()
  {
    Mpu6050_.header.stamp = this->get_clock()->now();
    Mpu6050_.header.frame_id = gyro_frame_id_;
    Mpu6050_.orientation_covariance[0] = 1e6;
    Mpu6050_.orientation_covariance[4] = 1e6;
    Mpu6050_.orientation_covariance[8] = 1e-6;
    Mpu6050_.angular_velocity_covariance[0] = 1e6;
    Mpu6050_.angular_velocity_covariance[4] = 1e6;
    Mpu6050_.angular_velocity_covariance[8] = 1e-6;
    Mpu6050_.linear_acceleration_covariance[0] = 1e-2;
    Mpu6050_.linear_acceleration_covariance[4] = 1e-2;
    Mpu6050_.linear_acceleration_covariance[8] = 1e-2;
    Mpu6050_.orientation_covariance[0] = 1e-2;
    Mpu6050_.orientation_covariance[4] = 1e-2;
    Mpu6050_.orientation_covariance[8] = 1e-3;
    imu_pub_->publish(Mpu6050_);
  }

  void Publish_Odom([[maybe_unused]] float dt)	//修改
  {
    // yaw转四元数
    tf2::Quaternion q;
    q.setRPY(0, 0, Robot_Pos_.Z);
    geometry_msgs::msg::Quaternion odom_quat;
    odom_quat = tf2::toMsg(q);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = this->get_clock()->now();
    odom.header.frame_id = odom_frame_id_;
    odom.pose.pose.position.x = Robot_Pos_.X;
    odom.pose.pose.position.y = Robot_Pos_.Y;
    odom.pose.pose.position.z = 0;
    odom.pose.pose.orientation = odom_quat;
    odom.child_frame_id = robot_frame_id_;

    odom.twist.twist.linear.x = Robot_Vel_.X;
    odom.twist.twist.linear.y = Robot_Vel_.Y;
    odom.twist.twist.angular.z = Robot_Vel_.Z;

    static double odom_pose_covariance[36] = {
      1e-2, 0, 0, 0, 0, 0,
      0, 1e-2, 0, 0, 0, 0,
      0, 0, 1e6, 0, 0, 0,
      0, 0, 0, 1e6, 0, 0,
      0, 0, 0, 0, 1e6, 0,
      0, 0, 0, 0, 0, 1e-3
    };
    static double odom_pose_covariance2[36] = {
      1e-9, 0, 0, 0, 0, 0,
      0, 1e-9, 0, 0, 0, 0,
      0, 0, 1e6, 0, 0, 0,
      0, 0, 0, 1e6, 0, 0,
      0, 0, 0, 0, 1e6, 0,
      0, 0, 0, 0, 0, 1e-9
    };
    static double odom_twist_covariance[36] = {
      1e-2, 0, 0, 0, 0, 0,
      0, 1e-2, 0, 0, 0, 0,
      0, 0, 1e-6, 0, 0, 0,
      0, 0, 0, 1e6, 0, 0,
      0, 0, 0, 0, 1e6, 0,
      0, 0, 0, 0, 0, 1e-3
    };
    static double odom_twist_covariance2[36] = {
      1e-9, 0, 0, 0, 0, 0,
      0, 1e-9, 0, 0, 0, 0,
      0, 0, 1e-9, 0, 0, 0,
      0, 0, 0, 1e6, 0, 0,
      0, 0, 0, 0, 1e6, 0,
      0, 0, 0, 0, 0, 1e-9
    };

    if (Robot_Vel_.X == 0 && Robot_Vel_.Y == 0 && Robot_Vel_.Z == 0)
    {
      memcpy(odom.pose.covariance.data(), odom_pose_covariance2, sizeof(odom_pose_covariance2));
      memcpy(odom.twist.covariance.data(), odom_twist_covariance2, sizeof(odom_twist_covariance2));
    }
    else
    {
      memcpy(odom.pose.covariance.data(), odom_pose_covariance, sizeof(odom_pose_covariance));
      memcpy(odom.twist.covariance.data(), odom_twist_covariance, sizeof(odom_twist_covariance));
    }
    odom_pub_->publish(odom);
    
    // 启用 EKF 时由 robot_localization 发布 odom_combined->base_footprint，避免双 TF
    if (publish_odom_tf_)
    {
      geometry_msgs::msg::TransformStamped odom_tf;
      odom_tf.header.stamp = odom.header.stamp;
      odom_tf.header.frame_id = odom_frame_id_;
      odom_tf.child_frame_id = robot_frame_id_;
      odom_tf.transform.translation.x = odom.pose.pose.position.x;
      odom_tf.transform.translation.y = odom.pose.pose.position.y;
      odom_tf.transform.translation.z = odom.pose.pose.position.z;
      odom_tf.transform.rotation = odom_quat;
      tf_broadcaster_->sendTransform(odom_tf);
    }
  }

  void Publish_Voltage()
  {
    static float Count_Voltage_Pub = 0;
    if (Count_Voltage_Pub++ > 10)
    {
      Count_Voltage_Pub = 0;
      std_msgs::msg::Float32 volt_msg;
      volt_msg.data = Power_voltage_;
      voltage_pub_->publish(volt_msg);
    }
  }

  bool Get_Sensor_Data()
  {
    uint8_t Receive_Data_Pr[RECEIVE_DATA_SIZE] = {0};
    if (!Stm32_Serial_.available())
      return false;
    Stm32_Serial_.read(Receive_Data_Pr, sizeof(Receive_Data_Pr));

    short j = 0, Header_Pos = 0, Tail_Pos = 0;
    for (j = 0; j < RECEIVE_DATA_SIZE; j++)
    {
      if (Receive_Data_Pr[j] == FRAME_HEADER)
        Header_Pos = j;
      else if (Receive_Data_Pr[j] == FRAME_TAIL)
        Tail_Pos = j;
    }
    if (!(Tail_Pos == (Header_Pos + 23) || Header_Pos == (1 + Tail_Pos)))
    {
      return false;
    }

    if (Tail_Pos == (Header_Pos + 23))
    {
      memcpy(Receive_Data_.rx, Receive_Data_Pr, sizeof(Receive_Data_.rx));
    }
    else if (Header_Pos == (1 + Tail_Pos))
    {
      for (j = 0; j < RECEIVE_DATA_SIZE; j++)
        Receive_Data_.rx[j] = Receive_Data_Pr[(j + Header_Pos) % RECEIVE_DATA_SIZE];
    }

    Receive_Data_.Frame_Header = Receive_Data_.rx[0];
    Receive_Data_.Frame_Tail = Receive_Data_.rx[23];
    if (Receive_Data_.Frame_Header == FRAME_HEADER && Receive_Data_.Frame_Tail == FRAME_TAIL)
    {
      uint8_t check_calc = 0;
      for (int k = 0; k < 22; k++)
        check_calc ^= Receive_Data_.rx[k];
      if (Receive_Data_.rx[22] == check_calc || (Header_Pos == (1 + Tail_Pos)))
      {
        // 与下发 vx 同号，避免里程计前后相反
        Robot_Vel_.X = Odom_Trans(Receive_Data_.rx[2], Receive_Data_.rx[3]);
        Robot_Vel_.Y = Odom_Trans(Receive_Data_.rx[4], Receive_Data_.rx[5]);
        Robot_Vel_.Z = Odom_Trans(Receive_Data_.rx[6], Receive_Data_.rx[7]);

        Mpu6050_Data_.accele_x_data = IMU_Trans(Receive_Data_.rx[8], Receive_Data_.rx[9]);
        Mpu6050_Data_.accele_y_data = IMU_Trans(Receive_Data_.rx[10], Receive_Data_.rx[11]);
        Mpu6050_Data_.accele_z_data = IMU_Trans(Receive_Data_.rx[12], Receive_Data_.rx[13]);
        Mpu6050_Data_.gyros_x_data = IMU_Trans(Receive_Data_.rx[14], Receive_Data_.rx[15]);
        Mpu6050_Data_.gyros_y_data = IMU_Trans(Receive_Data_.rx[16], Receive_Data_.rx[17]);
        Mpu6050_Data_.gyros_z_data = IMU_Trans(Receive_Data_.rx[18], Receive_Data_.rx[19]);

        // IMU单位换算
        Mpu6050_.linear_acceleration.x = Mpu6050_Data_.accele_x_data / ACCEl_RATIO;
        Mpu6050_.linear_acceleration.y = Mpu6050_Data_.accele_y_data / ACCEl_RATIO;
        Mpu6050_.linear_acceleration.z = Mpu6050_Data_.accele_z_data / ACCEl_RATIO;

        Mpu6050_.angular_velocity.x = Mpu6050_Data_.gyros_x_data * GYROSCOPE_RATIO;
        Mpu6050_.angular_velocity.y = Mpu6050_Data_.gyros_y_data * GYROSCOPE_RATIO;
        Mpu6050_.angular_velocity.z = Mpu6050_Data_.gyros_z_data * GYROSCOPE_RATIO;

        // Mahony解算四元数
        Quaternion_Solution(Mpu6050_.angular_velocity.x,
                            Mpu6050_.angular_velocity.y,
                            Mpu6050_.angular_velocity.z,
                            Mpu6050_.linear_acceleration.x,
                            Mpu6050_.linear_acceleration.y,
                            Mpu6050_.linear_acceleration.z,
                            Mpu6050_);

        // 电压解析
        short volt_raw = (Receive_Data_.rx[20] << 8) | Receive_Data_.rx[21];
        Power_voltage_ = volt_raw / 1000.0f + (volt_raw % 1000) * 0.001f;
        return true;
      }
    }
    return false;
  }

  void Control()
  {
    auto _Now = this->get_clock()->now();
    double Sampling_Time = (_Now - _Last_Time).seconds();
    if (Get_Sensor_Data())
    {
      // 里程计位置积分 和ROS1原版完全一致
      Robot_Pos_.X += (Robot_Vel_.X * cos(Robot_Pos_.Z) - Robot_Vel_.Y * sin(Robot_Pos_.Z)) * Sampling_Time;
      Robot_Pos_.Y += (Robot_Vel_.X * sin(Robot_Pos_.Z) + Robot_Vel_.Y * cos(Robot_Pos_.Z)) * Sampling_Time;
      Robot_Pos_.Z += Robot_Vel_.Z * Sampling_Time;

      Publish_Odom(Sampling_Time);
      Publish_ImuSensor();
      Publish_Voltage();
    }
    _Last_Time = _Now;
  }
};

// Quaternion_Solution实现
float InvSqrt(float number)
{
  volatile long i;
  volatile float x, y;
  volatile const float f = 1.5F;
  x = number * 0.5F;
  y = number;
  i = *((long *)&y);
  i = 0x5f375a86 - (i >> 1);
  y = *((float *)&i);
  y = y * (f - (x * y * y));
  return y;
}

void Quaternion_Solution(float gx, float gy, float gz, float ax, float ay, float az, sensor_msgs::msg::Imu &imu_msg)
{
  const float twoKp = 1.0f;
  const float twoKi = 0.0f;
  static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
  static float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f;

  float recipNorm;
  float halfvx, halfvy, halfvz;
  float halfex, halfey, halfez;

  if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)))
  {
    recipNorm = InvSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    halfvx = q1 * q3 - q0 * q2;
    halfvy = q0 * q1 + q2 * q3;
    halfvz = q0 * q0 - 0.5f + q3 * q3;

    halfex = (ay * halfvz - az * halfvy);
    halfey = (az * halfvx - ax * halfvz);
    halfez = (ax * halfvy - ay * halfvx);

    if (twoKi > 0.0f)
    {
      integralFBx += twoKi * halfex * (1.0f / SAMPLING_FREQ);
      integralFBy += twoKi * halfey * (1.0f / SAMPLING_FREQ);
      integralFBz += twoKi * halfez * (1.0f / SAMPLING_FREQ);
      gx += integralFBx;
      gy += integralFBy;
      gz += integralFBz;
    }
    else
    {
      integralFBx = 0.0f;
      integralFBy = 0.0f;
      integralFBz = 0.0f;
    }
    gx += twoKp * halfex;
    gy += twoKp * halfey;
    gz += twoKp * halfez;
  }

  gx *= (0.5f * (1.0f / SAMPLING_FREQ));
  gy *= (0.5f * (1.0f / SAMPLING_FREQ));
  gz *= (0.5f * (1.0f / SAMPLING_FREQ));

  float qa = q0, qb = q1, qc = q2;
  q0 += (-qb * gx - qc * gy - q3 * gz);
  q1 += (qa * gx + qc * gz - q3 * gy);
  q2 += (qa * gy - qb * gz + q3 * gx);
  q3 += (qa * gz + qb * gy - qc * gx);

  recipNorm = InvSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= recipNorm;
  q1 *= recipNorm;
  q2 *= recipNorm;
  q3 *= recipNorm;

  imu_msg.orientation.w = q0;
  imu_msg.orientation.x = q1;
  imu_msg.orientation.y = q2;
  imu_msg.orientation.z = q3;
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<WheeltecRobot>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

