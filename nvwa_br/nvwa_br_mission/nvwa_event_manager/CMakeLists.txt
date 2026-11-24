cmake_minimum_required(VERSION 3.8)
project(nvwa_event_manager CXX)

# 纯算法层（普通 CMake，无 ROS 依赖）：事件中断调度是任务层核心，
# 必须能在没有 ROS 的机器上单测 —— 现场最需要它可靠。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(${PROJECT_NAME} src/event_interrupt_manager.cpp)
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

# 手写最小 Config：普通 CMake 包也要能被 find_package 消费，
# 否则 ament 包（nvwa_br_mission 的事件调度器）在配置阶段直接失败。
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
  add_executable(test_event_interrupt_manager test/test_event_interrupt_manager.cpp)
  target_link_libraries(test_event_interrupt_manager ${PROJECT_NAME}
    GTest::gtest GTest::gtest_main)
  add_test(NAME test_event_interrupt_manager COMMAND test_event_interrupt_manager)

  # 任务检查点/中断状态机（远端 interrupt.hpp 移植过来的独立测试）
  add_executable(test_mission_checkpoint test/test_mission_checkpoint.cpp)
  target_link_libraries(test_mission_checkpoint ${PROJECT_NAME}
    GTest::gtest GTest::gtest_main)
  add_test(NAME test_mission_checkpoint COMMAND test_mission_checkpoint)
endif()
