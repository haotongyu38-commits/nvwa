cmake_minimum_required(VERSION 3.8)
project(nvwa_route_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)

# 路网最短路：纯算法（Dijkstra），无 ROS 依赖。
# 只算"许可的边 + 代价"，不碰 Nav2 —— 具体路径规划仍由 Nav2 负责，
# 这里给的是场地拓扑级的可通行性裁决（例如 R2 区是否允许穿越）。
add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}_targets)
ament_export_targets(${PROJECT_NAME}_targets HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  enable_testing()
  add_executable(nvwa_route_tests test/test_topology.cpp)
  target_link_libraries(nvwa_route_tests PRIVATE ${PROJECT_NAME})
  add_test(NAME nvwa_route_tests COMMAND nvwa_route_tests)
endif()

ament_package()
