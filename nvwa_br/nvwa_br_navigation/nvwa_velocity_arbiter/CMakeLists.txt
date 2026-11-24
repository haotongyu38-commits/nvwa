cmake_minimum_required(VERSION 3.8)
project(nvwa_velocity_arbiter CXX)

# 这是**唯一的 cmd_vel 出口**的仲裁核心。
# R7 把它放在 meic_vision_servo 里（用它的是底盘对位），但它服务于整个系统
# （ESTOP / 遥控 / 对位 / Nav2），因此按工作书迁到 nvwa_br_navigation。
# 迁移方式：整文件复制 + 仅改命名空间，逻辑与测试一行未动。

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

add_library(${PROJECT_NAME} src/velocity_arbiter.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_velocity_arbiter test/test_velocity_arbiter.cpp)
  target_link_libraries(test_velocity_arbiter ${PROJECT_NAME})
endif()

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
