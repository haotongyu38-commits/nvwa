cmake_minimum_required(VERSION 3.8)
project(nvwa_br_perception_core CXX)

# -Wall -Wextra -Wpedantic + -Werror=return-type：本包是三值逻辑的落地处，
# 任何一个"忘了 return 的分支"都会让算子静默返回上一个结果（表现为"某个视角
# 偶尔给出上一个件的位姿"），因此在编译期就必须拦住。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

# 上游唯一的算法依赖：规则常量、事实类型、几何、颜色、配置、世界状态表、TF 替身。
# **不要**把这里换成 rclcpp：整条感知链必须能在没装 ROS 的机器上编译与单测
# （离线回放、赛前笔记本、CI），ROS 适配在 nvwa_br_detector。
find_package(nvwa_facts REQUIRED)
find_package(yaml-cpp REQUIRED)

# OpenCV 只用到 core + imgproc：core 提供 cv::Mat，imgproc 提供
# connectedComponentsWithStats（2D 色度连通域的唯一实现）。
# 刻意不链 highgui/videoio：本包不显示、不采集，多链一个模块就多一份
# "在无显示环境里初始化失败"的风险。
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
if(OpenCV_VERSION VERSION_LESS 4.5)
  message(FATAL_ERROR
    "nvwa_br_perception_core 需要 OpenCV >= 4.5（当前 ${OpenCV_VERSION}，路径 ${OpenCV_DIR}）。\n"
    "  connectedComponentsWithStats 的 connectivity=4 语义在 4.0 之后才稳定。")
endif()
message(STATUS "nvwa_br_perception_core: OpenCV ${OpenCV_VERSION}（${OpenCV_DIR}）")

# ---------------------------------------------------------------------------
# 核心库：算子 / 传递区 / 预处理 / 事件 / 跟踪 / 编排 / 视角规划 / 节拍账
#
# 全部实现放在一个库里（而不是每个模块一个库）：它们之间是强耦合的同一套判据
# （算子被 pipeline 与 transfer 复用，事件读世界状态表），拆开只会制造链接顺序问题。
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME}
  src/operators.cpp
  src/transfer.cpp
  src/preprocess.cpp
  src/events.cpp
  src/tracking.cpp
  src/botsort.cpp
  src/pipeline.cpp
  src/view.cpp
  src/budget.cpp
  src/cuboid.cpp
  src/layer_alignment.cpp
  src/top_orientation.cpp
  src/rgbd_face_sampling.cpp
  src/tower_affiliation.cpp
  src/input_rate.cpp
  src/rgbd_pairing_queue.cpp
  src/geometry_segmentation.cpp
  src/geometry_evidence.cpp
  src/top_face.cpp
)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# cuboid.hpp 的 extract_edges_2d 对外暴露 cv::Mat（2D 棱线候选），因此 OpenCV
# include 必须 PUBLIC；其余模块（preprocess 等）内部用 cv::Mat，不额外暴露。
target_include_directories(${PROJECT_NAME} PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}
  PUBLIC nvwa_facts::nvwa_facts yaml-cpp
  PRIVATE ${OpenCV_LIBS}
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

# ---------------------------------------------------------------------------
# 可执行入口（script/）：节拍账报告 + 2D 预处理基准
# ---------------------------------------------------------------------------
add_executable(meic_vision_budget script/budget_report.cpp)
target_link_libraries(meic_vision_budget ${PROJECT_NAME})

add_executable(nvwa_br_perception_core_bench script/preprocess_bench.cpp)
target_link_libraries(nvwa_br_perception_core_bench ${PROJECT_NAME})

install(TARGETS meic_vision_budget nvwa_br_perception_core_bench
  DESTINATION lib/${PROJECT_NAME}
)

# ---------------------------------------------------------------------------
# 单测：与 Python 侧 tests/test_*.py 一条对一条
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_operators test/test_operators.cpp)
  target_link_libraries(test_operators ${PROJECT_NAME})

  ament_add_gtest(test_transfer test/test_transfer.cpp)
  target_link_libraries(test_transfer ${PROJECT_NAME})

  ament_add_gtest(test_pipeline test/test_pipeline.cpp)
  target_link_libraries(test_pipeline ${PROJECT_NAME})

  ament_add_gtest(test_events test/test_events.cpp)
  target_link_libraries(test_events ${PROJECT_NAME})

  ament_add_gtest(test_preprocess test/test_preprocess.cpp)
  target_link_libraries(test_preprocess ${PROJECT_NAME})

  ament_add_gtest(test_view_budget test/test_view_budget.cpp)
  target_link_libraries(test_view_budget ${PROJECT_NAME})

  ament_add_gtest(test_tracking test/test_tracking.cpp)
  target_link_libraries(test_tracking ${PROJECT_NAME})

  ament_add_gtest(test_input_rate test/test_input_rate.cpp)
  target_link_libraries(test_input_rate ${PROJECT_NAME})

  # 局部 RGB-D 实例分割：颜色候选 -> 三维实例。
  # 这组用例钉住的是"颜色连通域不许直接当方块"这条底线，
  # 对应的现场场景是红色横幅/桌面/同色背景与真件连通成一片。
  ament_add_gtest(test_geometry_segmentation test/test_geometry_segmentation.cpp)
  target_link_libraries(test_geometry_segmentation ${PROJECT_NAME})

  # 几何证据：只报观测到的东西，实测与推断分开，单面不伪造背面。
  ament_add_gtest(test_geometry_evidence test/test_geometry_evidence.cpp)
  target_link_libraries(test_geometry_evidence ${PROJECT_NAME})

  ament_add_gtest(test_cuboid test/test_cuboid.cpp)
  target_link_libraries(test_cuboid ${PROJECT_NAME})

  ament_add_gtest(test_layer_alignment test/test_layer_alignment.cpp)
  target_link_libraries(test_layer_alignment ${PROJECT_NAME})

  ament_add_gtest(test_top_orientation test/test_top_orientation.cpp)

  # 塔顶方向采样的证据边界：同步/面平面/覆盖率门控（P0-02）
  ament_add_gtest(test_rgbd_face_sampling test/test_rgbd_face_sampling.cpp)
  target_link_libraries(test_top_orientation ${PROJECT_NAME})

  ament_add_gtest(test_tower_affiliation test/test_tower_affiliation.cpp)
  target_link_libraries(test_tower_affiliation ${PROJECT_NAME})

  # 合成点云与位姿构造器：只被测试用，因此放在 test/ 下、随 gtest 一起编译。
  add_library(nvwa_br_perception_core_test_support STATIC test/test_support.cpp)
  target_include_directories(nvwa_br_perception_core_test_support PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/test
  )
  target_link_libraries(nvwa_br_perception_core_test_support PUBLIC ${PROJECT_NAME})
  foreach(test_name
      test_operators test_transfer test_pipeline test_events test_view_budget test_tracking
      test_cuboid test_layer_alignment test_top_orientation test_tower_affiliation
      test_rgbd_face_sampling)
    target_link_libraries(${test_name} nvwa_br_perception_core_test_support)
  endforeach()
endif()

ament_export_include_directories(include)
ament_export_dependencies(nvwa_facts yaml-cpp)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
