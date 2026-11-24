cmake_minimum_required(VERSION 3.8)
project(point_lio_adapter)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nvwa_interfaces REQUIRED)

# 纯逻辑库：不依赖 rclcpp，离线回放 rosbag 时可以直接用同一份代码
add_library(${PROJECT_NAME}
  src/odometry_zero.cpp
  src/localization_mode.cpp
  src/localization_health.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 2 节点：只做话题/时间戳/健康状态，归零与模式规则全部在库里
add_executable(${PROJECT_NAME}_node src/localization_node.cpp)
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp nav_msgs geometry_msgs nvwa_interfaces)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node
  EXPORT ${PROJECT_NAME}_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  # 可执行文件必须落在 lib/<包名>/，否则 `ros2 run` 找不到
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_odometry_zero test/test_odometry_zero.cpp)
  target_link_libraries(test_odometry_zero ${PROJECT_NAME})

  ament_add_gtest(test_localization_mode test/test_localization_mode.cpp)
  target_link_libraries(test_localization_mode ${PROJECT_NAME})

  ament_add_gtest(test_localization_health test/test_localization_health.cpp)
  target_link_libraries(test_localization_health ${PROJECT_NAME})
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(${PROJECT_NAME}_targets)
ament_export_dependencies(Eigen3 rclcpp nav_msgs geometry_msgs nvwa_interfaces)
ament_package()
