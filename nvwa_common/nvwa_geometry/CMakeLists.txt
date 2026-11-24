cmake_minimum_required(VERSION 3.8)
project(nvwa_geometry)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

# 纯几何层：**header-only INTERFACE 库**。
# 不依赖 ROS，只依赖 Eigen —— 现场离线单测与回放都能直接编译（验收 C05）。
add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} INTERFACE Eigen3::Eigen)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}_targets)
ament_export_targets(${PROJECT_NAME}_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  enable_testing()
  add_executable(nvwa_geometry_core_tests test/test_core.cpp)
  target_link_libraries(nvwa_geometry_core_tests PRIVATE ${PROJECT_NAME})
  add_test(NAME nvwa_geometry_core_tests COMMAND nvwa_geometry_core_tests)

  add_executable(nvwa_plane_tests test/test_plane_geometry.cpp)
  target_link_libraries(nvwa_plane_tests PRIVATE ${PROJECT_NAME})
  add_test(NAME nvwa_plane_tests COMMAND nvwa_plane_tests)

  add_executable(nvwa_pose_tests test/test_pose_fusion.cpp)
  target_link_libraries(nvwa_pose_tests PRIVATE ${PROJECT_NAME})
  add_test(NAME nvwa_pose_tests COMMAND nvwa_pose_tests)

  add_executable(nvwa_corner_tests test/test_corner_matcher.cpp)
  target_link_libraries(nvwa_corner_tests PRIVATE ${PROJECT_NAME})
  add_test(NAME nvwa_corner_tests COMMAND nvwa_corner_tests)
endif()

ament_package()
