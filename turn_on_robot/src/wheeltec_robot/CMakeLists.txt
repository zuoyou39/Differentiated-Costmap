cmake_minimum_required(VERSION 3.8)
project(wheeltec_robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(serial REQUIRED)

find_package(tf2_ros REQUIRED)      # 新增



add_executable(wheeltec_robot_node src/wheeltec_robot_node.cpp)
target_include_directories(wheeltec_robot_node PRIVATE src/)
ament_target_dependencies(wheeltec_robot_node
  rclcpp
  nav_msgs
  sensor_msgs
  std_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
  serial
  tf2_ros
)

install(TARGETS
  wheeltec_robot_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

