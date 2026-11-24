cmake_minimum_required(VERSION 3.8)
project(nvwa_facts CXX)

# -Wall -Wextra -Wpedantic：本包是"规则与判据"的唯一来源，任何一处隐式转换
# （比如把 TruthValue 当 bool、把 size_t 和 int 混用）都值得在编译期就拦下来。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
# yaml-cpp 是本包**唯一**的外部依赖。刻意不依赖 rclcpp / ament_index_cpp：
# 这一层必须能在没装 ROS 的机器上编译与单测（离线回放、赛前笔记本）。
find_package(yaml-cpp REQUIRED)

# ---------------------------------------------------------------------------
# 核心库
#   rules / contracts / types   —— 规则常量与事实类型（其余模块的共同底座）
#   geometry / color            —— 几何与颜色算法
#   config / world_state / tf   —— 配置、世界状态表、TF 替身
#   terminal / calibration      —— 终端渲染与标定纯计算
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME}
  src/rules.cpp
  src/contracts.cpp
  src/types.cpp
  src/geometry.cpp
  src/color.cpp
  src/config.cpp
  src/world_state.cpp
  src/tf.cpp
  src/terminal.cpp
  src/calibration.cpp
  src/camera_frame.cpp
  src/observation_time.cpp
)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# PUBLIC：config.hpp 的 VisionConfig::raw 是 YAML::Node，消费者需要 libyaml-cpp。
target_link_libraries(${PROJECT_NAME} PUBLIC yaml-cpp)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

# ---------------------------------------------------------------------------
# 单测：规则对齐、几何、颜色、配置、世界状态、标定
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_rules test/test_rules.cpp)

  target_link_libraries(test_rules ${PROJECT_NAME})

  # V3 规则快照：任何常量/条号回退都会红（P0-01）
  ament_add_gtest(test_rules_v3_snapshot test/test_rules_v3_snapshot.cpp)
  target_link_libraries(test_rules_v3_snapshot ${PROJECT_NAME})

  ament_add_gtest(test_observation_time test/test_observation_time.cpp)
  target_link_libraries(test_observation_time ${PROJECT_NAME})

  ament_add_gtest(test_camera_frame test/test_camera_frame.cpp)
  target_link_libraries(test_camera_frame ${PROJECT_NAME})

  ament_add_gtest(test_geometry test/test_geometry.cpp)
  target_link_libraries(test_geometry ${PROJECT_NAME})

  ament_add_gtest(test_color test/test_color.cpp)
  target_link_libraries(test_color ${PROJECT_NAME})

  ament_add_gtest(test_config test/test_config.cpp)
  target_link_libraries(test_config ${PROJECT_NAME})

  ament_add_gtest(test_world_state test/test_world_state.cpp)
  target_link_libraries(test_world_state ${PROJECT_NAME})

  ament_add_gtest(test_calibration test/test_calibration.cpp)
  target_link_libraries(test_calibration ${PROJECT_NAME})
endif()

ament_export_include_directories(include)
ament_export_dependencies(yaml-cpp)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
