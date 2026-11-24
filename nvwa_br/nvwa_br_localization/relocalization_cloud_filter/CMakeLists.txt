cmake_minimum_required(VERSION 3.8)
project(relocalization_cloud_filter)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2_ros REQUIRED)

# 纯函数库：不依赖 ROS，单测和离线回放可以直接用
add_library(${PROJECT_NAME} src/cloud_filter.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} PUBLIC ${PCL_LIBRARIES})
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

# ROS 2 节点：只做 TF / 时间戳 / 话题 / 统计，过滤逻辑全部在库里
add_executable(${PROJECT_NAME}_node src/relocalization_cloud_filter_node.cpp)
# 用 ament_target_dependencies：pcl_conversions 在 Humble 下不导出独立 imported target，
# 直接写 target 名会拿不到 include 目录。
ament_target_dependencies(${PROJECT_NAME}_node
  rclcpp sensor_msgs diagnostic_msgs pcl_conversions tf2_ros)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node
  EXPORT ${PROJECT_NAME}_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME} OPTIONAL)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cloud_filter test/test_cloud_filter.cpp)
  target_link_libraries(test_cloud_filter ${PROJECT_NAME})

  ament_add_gtest(test_timing_stats test/test_timing_stats.cpp)
  target_link_libraries(test_timing_stats ${PROJECT_NAME})
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(${PROJECT_NAME}_targets)
ament_export_dependencies(rclcpp sensor_msgs diagnostic_msgs pcl_conversions tf2_ros)
ament_package()
