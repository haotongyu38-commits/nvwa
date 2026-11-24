cmake_minimum_required(VERSION 3.8)
project(nvwa_lidar_sim_feed)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

add_executable(lidar_sim_feed src/lidar_sim_feed.cpp)
ament_target_dependencies(lidar_sim_feed rclcpp sensor_msgs livox_ros_driver2)

install(TARGETS lidar_sim_feed DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
ament_package()
