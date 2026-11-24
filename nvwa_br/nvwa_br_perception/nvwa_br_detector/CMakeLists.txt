cmake_minimum_required(VERSION 3.8)
project(nvwa_br_detector CXX)

# -Wall -Wextra -Wpedantic + -Werror=return-type：本包是"事实 -> 消息"的唯一出口，
# 任何一个漏写的分支都会让某类事实静默停在上一帧的值上（行为树照旧按旧值行动）。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

# ROS 通信
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# 本仓库的公共库与核心库（**头文件已定稿，不允许修改**；缺能力在本包内加适配）
find_package(nvwa_facts REQUIRED)
find_package(nvwa_br_perception_core REQUIRED)
find_package(nvwa_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)

# ---------------------------------------------------------------------------
# OpenCV
#
# **不使用 cv_bridge**：它是照系统 OpenCV 4.5.4 编译的，与本仓库要求的 4.10 同进程
# 会出事（两份 OpenCV 的 cv::Mat ABI 与静态初始化都不可控）。图像消息按
# servo_node.cpp 里 to_bgr_mat() 的写法手工包成 cv::Mat。
#
# 组件说明（比"只列 core/imgproc"多出来的三个，每个都是功能必需）：
#   highgui   —— 调试窗口 imshow/waitKey；
#   imgcodecs —— --save 需要 imencode（highgui 不含编码）；
#   calib3d + objdetect —— O_tag：solvePnP/projectPoints/Rodrigues 与 aruco。
# 少任何一个，TAG 算子或 --save 就只能留空实现。
# ---------------------------------------------------------------------------
find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui imgcodecs calib3d objdetect)
if(OpenCV_VERSION VERSION_LESS 4.7)
  message(FATAL_ERROR
    "nvwa_br_detector 需要 OpenCV >= 4.7（当前 ${OpenCV_VERSION}，路径 ${OpenCV_DIR}）。\n"
    "  cv::aruco::ArucoDetector 从 4.7 起才有；系统 4.5.4 请改用 /usr/local 的 4.10。")
endif()
message(STATUS "nvwa_br_detector: OpenCV ${OpenCV_VERSION}（${OpenCV_DIR}）")

# 中文字形：面板标签是中文，OpenCV 自带的 Hershey 字体不含 CJK。
find_package(Freetype REQUIRED)

# ---------------------------------------------------------------------------
# 库：映射 / 准入 / 渲染 / 节点
#
# 做成库而不是直接编进可执行文件，是为了让 gtest 能只测纯函数部分
# （枚举编码、请求准入、JSON、渲染），不需要起 rclcpp 上下文。
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME}
  src/convert.cpp
  src/request_guard.cpp
  src/debug_view.cpp
  src/target_display_state.cpp
  src/stone_transfer.cpp
  src/node.cpp
  src/replay.cpp
)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  # OpenCV 的 include 目录必须 PUBLIC：对外头文件里就有 cv::Mat（调试窗口的帧结构）。
  ${OpenCV_INCLUDE_DIRS}
)

# 注意：这里必须用**无关键字**形式。ament_target_dependencies 内部是
# target_link_libraries(<target> <libs...>) 的 plain 签名，两种签名混用 CMake 会直接报错。
target_link_libraries(${PROJECT_NAME}
  nvwa_facts::nvwa_facts
  nvwa_br_perception_core::nvwa_br_perception_core
  yaml-cpp
  ${OpenCV_LIBS}
  Freetype::Freetype
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs tf2 tf2_ros nvwa_interfaces
)

# ---------------------------------------------------------------------------
# 可执行文件：包名与可执行文件名保持不变（bringup 的 launch 直接引用它们）
#
# 两者共用 src/main.cpp，靠编译期宏选择顶层入口（理由见 main.cpp 顶部注释）。
# ---------------------------------------------------------------------------
add_executable(meic_vision_node src/main.cpp)
target_compile_definitions(meic_vision_node PRIVATE MEIC_VISION_ENTRY_NODE)
target_link_libraries(meic_vision_node ${PROJECT_NAME})

add_executable(meic_vision_debug src/main.cpp)
target_compile_definitions(meic_vision_debug PRIVATE MEIC_VISION_ENTRY_DEBUG)
target_link_libraries(meic_vision_debug ${PROJECT_NAME})

# 离线候选回放：不初始化 ROS，纯函数读图 -> scan -> 叠加 -> 落盘。
add_executable(meic_vision_replay src/replay_main.cpp)
target_link_libraries(meic_vision_replay ${PROJECT_NAME})

install(TARGETS meic_vision_node meic_vision_debug meic_vision_replay
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# ---------------------------------------------------------------------------
# 单测：与 Python 的 tests/test_convert.py / tests/test_ros_guard.py /
# tests/test_debug_view.py + test/test_nvwa_br_detector.py 一条对一条
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_logo_source_merge test/test_logo_source_merge.cpp)
  target_include_directories(test_logo_source_merge PRIVATE include)

  # 接线守卫：node.cpp 的采样循环不得提前丢弃 UNKNOWN 颜色（审查项 8）
  ament_add_gtest(test_top_orientation_wiring test/test_top_orientation_wiring.cpp)
  target_compile_definitions(test_top_orientation_wiring
    PRIVATE PACKAGE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

  ament_add_gtest(test_stone_transfer test/test_stone_transfer.cpp)
  target_link_libraries(test_stone_transfer ${PROJECT_NAME} ${OpenCV_LIBS})

  ament_add_gtest(test_detector test/test_detector.cpp)
  # OpenCV 显式再链一次：测试直接用 cv::Mat 断言画面内容，不依赖库的传递性。
  target_link_libraries(test_detector ${PROJECT_NAME} ${OpenCV_LIBS})

  # V0：同步门控与双相机布局的单测。
  # 单独一个目标而不是塞进 test_detector：这一组只依赖纯函数（无 ROS 运行时、
  # 无话题），跑得快，且失败时定位明确 —— 门控错了和消息转换错了是完全不同的 bug。
  ament_add_gtest(test_debug_view test/test_debug_view.cpp)
  target_include_directories(test_debug_view PRIVATE src)
  target_link_libraries(test_debug_view ${PROJECT_NAME} ${OpenCV_LIBS})
endif()

ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp sensor_msgs nav_msgs geometry_msgs std_msgs tf2 tf2_ros nvwa_interfaces
  nvwa_facts nvwa_br_perception_core yaml-cpp
)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
