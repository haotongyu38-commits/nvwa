cmake_minimum_required(VERSION 3.8)
project(nvwa_tracking CXX)

# 纯算法层：**故意不用 ament_cmake**。
# 验收表 C05 要求"纯库在没有 ROS 的机器上也能构建 + 跑单测"，用普通 CMake
# 才能真的验证这件事（ament 一进来就隐式依赖 ROS 环境）。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(${PROJECT_NAME} src/tower_registry.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

include(GNUInstallDirs)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(EXPORT ${PROJECT_NAME}Targets
  FILE ${PROJECT_NAME}Targets.cmake
  NAMESPACE nvwa::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME})

# 手写一个最小 Config：普通 CMake 包也用 find_package 才能被下游（例如 nvwa_change_detector）
# 正常消费。没有这个文件，下游会在 CMake 配置阶段报 "nvwa_tracking_DIR not found"。
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake"
  "include(\"\${CMAKE_CURRENT_LIST_DIR}/${PROJECT_NAME}Targets.cmake\")\n")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake"
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME})

# include(CTest) 而不是裸 enable_testing()：它会定义 BUILD_TESTING 选项并生成
# DartConfiguration.tcl。少了它，colcon test 会报 "Cannot find file: DartConfiguration.tcl"，
# 测试看起来跑了其实一条没执行（踩过）。
include(CTest)

if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(test_tower_registry test/test_tower_registry.cpp)
  target_link_libraries(test_tower_registry ${PROJECT_NAME}
    GTest::gtest GTest::gtest_main)
  add_test(NAME test_tower_registry COMMAND test_tower_registry)
endif()
