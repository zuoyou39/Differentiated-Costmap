cmake_minimum_required(VERSION 3.8)
project(semantic_diff_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(semantic_obstacle_msgs REQUIRED)

include_directories(include)

add_library(semantic_diff_nav_costmap SHARED
  src/semantic_cost_velocity_layer.cpp
)
ament_target_dependencies(semantic_diff_nav_costmap
  rclcpp nav2_costmap_2d pluginlib nav_msgs geometry_msgs std_msgs semantic_obstacle_msgs
  tf2 tf2_ros tf2_geometry_msgs
)

add_library(semantic_diff_nav_controller SHARED
  src/semantic_mpc_controller.cpp
)
ament_target_dependencies(semantic_diff_nav_controller
  rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav2_util
  pluginlib nav_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs
)

pluginlib_export_plugin_description_file(nav2_costmap_2d plugin_costmap.xml)
pluginlib_export_plugin_description_file(nav2_core plugin_controller.xml)

install(TARGETS semantic_diff_nav_costmap semantic_diff_nav_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES plugin_costmap.xml plugin_controller.xml
  DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(semantic_diff_nav_costmap semantic_diff_nav_controller)
ament_export_dependencies(
  rclcpp rclcpp_lifecycle nav2_costmap_2d nav2_core nav2_util
  pluginlib nav_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs semantic_obstacle_msgs
)

ament_package()
