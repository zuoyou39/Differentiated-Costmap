cmake_minimum_required(VERSION 3.8)
project(semantic_inflation_vis)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(semantic_obstacle_msgs REQUIRED)

add_executable(semantic_inflation_vis src/semantic_inflation_vis.cpp)

ament_target_dependencies(semantic_inflation_vis
  rclcpp
  nav_msgs
  visualization_msgs
  semantic_obstacle_msgs
)

install(TARGETS
  semantic_inflation_vis
  DESTINATION lib/${PROJECT_NAME}
)

install(
  FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
