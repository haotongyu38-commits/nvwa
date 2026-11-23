cmake_minimum_required(VERSION 3.8)
project(nvwa_align_request_bridge CXX)

# 视觉对齐请求 -> 唯一速度出口（velocity_arbiter）。
# 本包是整改项：R7 的 meic_vision_servo 曾经自己发 geometry_msgs/Twist，
# 与 Nav2/遥控抢方向盘；现在视觉只发 ServoVelocity 请求，本节点是唯一转换点。

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nvwa_interfaces REQUIRED)
find_package(nvwa_velocity_arbiter REQUIRED)

add_library(${PROJECT_NAME}_core src/align_command.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  nvwa_interfaces::nvwa_interfaces nvwa_velocity_arbiter::nvwa_velocity_arbiter)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(${PROJECT_NAME}_node src/bridge_node.cpp)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_core rclcpp::rclcpp
  std_msgs::std_msgs geometry_msgs::geometry_msgs)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}_core
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS ${PROJECT_NAME}_node RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_align_command test/test_align_command.cpp)
  target_link_libraries(test_align_command ${PROJECT_NAME}_core)
endif()

ament_export_include_directories(include)
ament_export_dependencies(nvwa_interfaces nvwa_velocity_arbiter rclcpp)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
