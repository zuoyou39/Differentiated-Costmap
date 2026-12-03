cmake_minimum_required(VERSION 3.8)
project(obstacle_fusion)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(semantic_obstacle_msgs REQUIRED)

find_package(message_filters REQUIRED)


include_directories(include)
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${cv_bridge_INCLUDE_DIRS})

add_executable(fusion_node
  src/fusion_node.cpp
  src/adaptive_dbscan.cpp
  src/obstacle_cluster.cpp
  src/semantic_match.cpp
  src/grid_map_pub.cpp
)
ament_target_dependencies(fusion_node
  rclcpp
  sensor_msgs
  std_msgs
  visualization_msgs
  nav_msgs
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
  pcl_ros
  cv_bridge
  OpenCV
  Eigen3
  semantic_obstacle_msgs
)

target_link_libraries(fusion_node ${OpenCV_LIBS})
target_link_libraries(fusion_node ${cv_bridge_LIBRARIES})

install(TARGETS
  fusion_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch include
  DESTINATION share/${PROJECT_NAME}/
)


ament_package()
