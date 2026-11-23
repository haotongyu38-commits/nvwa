cmake_minimum_required(VERSION 3.8)
project(nvwa_change_detector CXX)

# 纯算法层（普通 CMake）：塔变化检测要能在没有 ROS 的环境下单独测。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 观测/记录结构体来自 nvwa_tracking（三身份注册表），不重复定义一份。
find_package(nvwa_tracking REQUIRED)

add_library(${PROJECT_NAME} src/tower_change_detector.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC nvwa::nvwa_tracking)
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
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake"
  "include(\\"\\${CMAKE_CURRENT_LIST_DIR}/nvwa_trackingConfig.cmake\\")\n"
  "include(\\"\\${CMAKE_CURRENT_LIST_DIR}/${PROJECT_NAME}Targets.cmake\\")\n")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}Config.cmake"
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME})

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(test_tower_change_detector test/test_tower_change_detector.cpp)
  target_link_libraries(test_tower_change_detector ${PROJECT_NAME}
    GTest::gtest GTest::gtest_main)
  add_test(NAME test_tower_change_detector COMMAND test_tower_change_detector)
endif()
