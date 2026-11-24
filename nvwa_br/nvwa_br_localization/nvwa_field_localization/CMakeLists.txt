cmake_minimum_required(VERSION 3.8)
project(nvwa_field_localization)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

# 场地特征定位：SE(2) local->map 估计（点/线约束 + 可观测性判定）。
# **明确不是 6DoF 场地 SLAM**：平面假设下只给 x/y/yaw 与信息矩阵，
# 高度与滚转俯仰由里程计提供 —— 说成 SLAM 会让下游误信。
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
  add_executable(nvwa_field_localization_tests test/test_field_localization.cpp)
  target_link_libraries(nvwa_field_localization_tests PRIVATE ${PROJECT_NAME})
  add_test(NAME nvwa_field_localization_tests COMMAND nvwa_field_localization_tests)
endif()

ament_package()
