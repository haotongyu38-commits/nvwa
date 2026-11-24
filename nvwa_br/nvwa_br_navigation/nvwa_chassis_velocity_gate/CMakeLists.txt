cmake_minimum_required(VERSION 3.8)
project(nvwa_chassis_velocity_gate CXX)

# 底盘速度安全闸门：把"能算出来的速度"和"允许发给底盘的速度"分开。
#
# 上游 fake_vel_transform 有状态：它把最后一条非零速度缓存下来、在 odom+local_plan
# 同步回调里反复重发；零速时只发一帧零、**不清缓存**。所以"车已停、导航已取消，
# 底盘却又走一下"是真实存在的失效模式。
#
# 按项目规则不改上游源码，从外面加闸门：放行权来自导航命令本身，数值来自变换结果。

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nvwa_interfaces REQUIRED)

# 核心逻辑不依赖 ROS：可以脱离图单独测。
add_library(${PROJECT_NAME}_core src/chassis_velocity_gate.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(${PROJECT_NAME}_node src/gate_node.cpp)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_core)
target_include_directories(${PROJECT_NAME}_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp geometry_msgs std_msgs nvwa_interfaces)

install(DIRECTORY include/ DESTINATION include)
# 可执行必须装到 lib/${PROJECT_NAME}：装到 bin 会让 `ros2 run` 报
# "No executable found"（本仓库踩过）。
install(TARGETS ${PROJECT_NAME}_core
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_chassis_velocity_gate test/test_chassis_velocity_gate.cpp)
  target_link_libraries(test_chassis_velocity_gate ${PROJECT_NAME}_core)
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp geometry_msgs std_msgs nvwa_interfaces)
ament_package()
