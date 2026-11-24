cmake_minimum_required(VERSION 3.8)
project(nvwa_br_mission_runner CXX)

# -Wall -Wextra -Wpedantic：这一层放的是"放错一层就把分送给对方"的判定，
# 任何一处隐式转换（把 Truth 当 bool、把 int 和 size_t 混用）都值得在编译期拦下来。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(nvwa_facts REQUIRED)
find_package(nvwa_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

# ---------------------------------------------------------------------------
# 三个目标的划分（见 docs/p0_mission_runner_design.md §3.1）
#
#   mission_domain   纯 C++17，无 ROS。规则、状态机、时钟、事实门控、黑板。
#   mission_convert  依赖 nvwa_interfaces（消息类型），**不依赖 rclcpp**。
#                    所以"字段搬错/枚举映射错/时间戳取错"可以用普通 gtest 覆盖。
#   mission_ros      依赖 rclcpp。只做订阅与翻译，薄到只剩接线。
#
# 这个划分不是洁癖：把门控逻辑放进 ROS 回调里，就只能靠"起节点、发消息、等超时"
# 来测 TTL 边界和乱序到达，那种测试又慢又不可靠，于是没人跑。
# ---------------------------------------------------------------------------

add_library(mission_domain
  src/clock.cpp
  src/domain.cpp
  src/guards.cpp
  src/state_machine.cpp
  src/fact.cpp
  src/blackboard.cpp
  src/bt.cpp
  src/action_node.cpp
  src/mission_tree.cpp
)
set_target_properties(mission_domain PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(mission_domain PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(mission_domain PUBLIC nvwa_facts::nvwa_facts)

add_library(mission_convert src/convert.cpp)
set_target_properties(mission_convert PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(mission_convert PUBLIC mission_domain ${nvwa_interfaces_TARGETS})

add_library(mission_ros
  src/node.cpp
  src/ros_transport.cpp
  src/mock_actions.cpp
)
set_target_properties(mission_ros PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(mission_ros PUBLIC mission_convert rclcpp::rclcpp rclcpp_action::rclcpp_action)

# ---------------------------------------------------------------------------
# 可执行文件
# ---------------------------------------------------------------------------
#! 决策探针：只用纯域层（无 ROS），把真实判据跑在随机场景上。
add_executable(nuwa_decision_probe src/decision_probe.cpp)
target_link_libraries(nuwa_decision_probe mission_domain)

add_executable(nuwa_mission_blackboard src/main.cpp)
target_link_libraries(nuwa_mission_blackboard mission_ros)

install(TARGETS mission_domain mission_convert mission_ros
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS nuwa_mission_blackboard RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

# ---------------------------------------------------------------------------
# 单测
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_place_branch test/test_place_branch.cpp)
  target_link_libraries(test_place_branch mission_domain)

  ament_add_gtest(test_clock test/test_clock.cpp)
  target_link_libraries(test_clock mission_domain)

  ament_add_gtest(test_domain test/test_domain.cpp)
  target_link_libraries(test_domain mission_domain)

  ament_add_gtest(test_guards test/test_guards.cpp)
  target_link_libraries(test_guards mission_domain)

  ament_add_gtest(test_state_machine test/test_state_machine.cpp)
  target_link_libraries(test_state_machine mission_domain)

  ament_add_gtest(test_fact test/test_fact.cpp)
  target_link_libraries(test_fact mission_domain)

  ament_add_gtest(test_placement_gate test/test_placement_gate.cpp)
  target_link_libraries(test_placement_gate mission_domain)

  # 门控输入的生产装配（审查项 10）：黑板事实 -> PlacementInput
  ament_add_gtest(test_placement_input test/test_placement_input.cpp)
  target_link_libraries(test_placement_input mission_domain)

  ament_add_gtest(test_blackboard test/test_blackboard.cpp)
  target_link_libraries(test_blackboard mission_domain)

  ament_add_gtest(test_bt test/test_bt.cpp)
  target_link_libraries(test_bt mission_domain)

  ament_add_gtest(test_action_node test/test_action_node.cpp)
  target_link_libraries(test_action_node mission_domain)

  ament_add_gtest(test_mission_tree test/test_mission_tree.cpp)
  target_link_libraries(test_mission_tree mission_domain)

  ament_add_gtest(test_convert test/test_convert.cpp)
  target_link_libraries(test_convert mission_convert)

  # 接线测试：起节点 + 发消息，只验"话题名对不对、回调有没有接上"。
  ament_add_gtest(test_node_wiring test/test_node_wiring.cpp)
  target_link_libraries(test_node_wiring mission_ros)

  # 传输层 vs mock server：验证 token 映射、结果映射、cancel、迟到结果。
  ament_add_gtest(test_ros_transport test/test_ros_transport.cpp)
  target_link_libraries(test_ros_transport mission_ros)
endif()

ament_export_include_directories(include)
ament_export_dependencies(nvwa_facts nvwa_interfaces rclcpp rclcpp_action)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
