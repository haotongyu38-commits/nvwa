cmake_minimum_required(VERSION 3.8)
project(mid360_listener)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

add_executable(mid360_listener_node src/mid360_listener_node.cpp)
ament_target_dependencies(mid360_listener_node
  rclcpp
  sensor_msgs
  livox_ros_driver2
)

install(TARGETS mid360_listener_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
