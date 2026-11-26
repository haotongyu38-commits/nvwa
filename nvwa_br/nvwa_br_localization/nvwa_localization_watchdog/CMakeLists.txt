cmake_minimum_required(VERSION 3.8)
project(nvwa_localization_watchdog)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nvwa_interfaces REQUIRED)
# 协方差/退化的数学判据只有一份实现，放在 nvwa_registration_health。
# Watchdog 只做时序与证据策略，不重复实现同一套矩阵分析。
find_package(nvwa_registration_health REQUIRED)

add_library(${PROJECT_NAME}_core
  src/watchdog_core.cpp
  src/registration_evidence_gate.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  Eigen3::Eigen
  nvwa_registration_health::nvwa_registration_health)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(${PROJECT_NAME}_node src/watchdog_node.cpp)
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp tf2_ros nav_msgs diagnostic_msgs nvwa_interfaces)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_core)

install(TARGETS ${PROJECT_NAME}_core
  EXPORT ${PROJECT_NAME}_targets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS ${PROJECT_NAME}_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_watchdog_core test/test_watchdog_core.cpp)
  target_link_libraries(test_watchdog_core ${PROJECT_NAME}_core)

  ament_add_gtest(test_registration_evidence_gate test/test_registration_evidence_gate.cpp)
  target_link_libraries(test_registration_evidence_gate ${PROJECT_NAME}_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core)
ament_export_targets(${PROJECT_NAME}_targets)
ament_export_dependencies(Eigen3 rclcpp tf2_ros nav_msgs diagnostic_msgs nvwa_interfaces)
ament_package()
