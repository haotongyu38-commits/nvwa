cmake_minimum_required(VERSION 3.8)
project(nvwa_localization_health)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nvwa_interfaces REQUIRED)

add_library(${PROJECT_NAME}_core src/health_fusion.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(${PROJECT_NAME}_node src/health_aggregator_node.cpp)
ament_target_dependencies(${PROJECT_NAME}_node rclcpp nvwa_interfaces)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_core)

# 注意 RUNTIME 必须是 lib/${PROJECT_NAME}：装到 bin 会让 `ros2 run` 找不到。
install(TARGETS ${PROJECT_NAME}_core
  EXPORT ${PROJECT_NAME}_targets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS ${PROJECT_NAME}_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_health_fusion test/test_health_fusion.cpp)
  target_link_libraries(test_health_fusion ${PROJECT_NAME}_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core)
ament_export_targets(${PROJECT_NAME}_targets)
ament_export_dependencies(rclcpp nvwa_interfaces)
ament_package()
