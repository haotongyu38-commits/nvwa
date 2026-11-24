cmake_minimum_required(VERSION 3.8)
project(nvwa_br_bringup CXX)

# -Wall -Wextra：本包的可执行文件是**现场工具**，出事时没人有时间读源码。
# 任何"未使用参数 / 隐式窄化 / 有符号无符号混用"都值得在编译期拦下来。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)
# 规则常量、配置解析、标定纯计算都在公共库里；本包只负责"接 ROS + 取数据 + 打印/落盘"。
find_package(nvwa_facts REQUIRED)

# ---------------------------------------------------------------------------
# OpenCV：必须 >= 4.7
#
# 两个理由：
#   1. ArUco 从 4.7 起并入 objdetect（`cv::aruco::ArucoDetector`），更早的版本要
#      opencv_contrib 才拿得到，`#include <opencv2/aruco.hpp>` 会直接编译失败；
#   2. 必须与推理侧同版本：系统自带的 4.5.4 与 /usr/local 的 4.10 不能同进程混用
#      （实测会出现 cv::Mat 的 ABI / dnn 断言问题）。本包链接 /usr/local 的 4.10，
#      并且**不用 cv_bridge**，图像消息在 image_helpers.cpp 里手工包成 cv::Mat。
# ---------------------------------------------------------------------------
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui calib3d objdetect)
if(OpenCV_VERSION VERSION_LESS 4.7)
  message(FATAL_ERROR
    "nvwa_br_bringup 需要 OpenCV >= 4.7（当前 ${OpenCV_VERSION}，路径 ${OpenCV_DIR}）。\n"
    "  calib_extrinsics 依赖 objdetect 里的 cv::aruco（4.7 之后才并入）。")
endif()

# ---------------------------------------------------------------------------
# 工具库：五个可执行文件共用的"薄工具层"
#   script_util      —— 单键输入、Ctrl-C 安全退出、YAML 片段、参数解析
#   dataset_layout   —— 数据集目录命名、meta/label/tf/odom 的 YAML 拼装、.npy 头
#   image_helpers    —— ROS Image -> cv::Mat（手工包装，不用 cv_bridge）
#
# 为什么抽成库并把"纯逻辑"（命名/字段拼装/按键解析/npy 头）与 ROS 分开：
# 这些部分能脱离相机与 ROS 单测，标定/采集出问题时可以先怀疑数据而不是环境。
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME}_tools
  src/args.cpp
  src/script_util.cpp
  src/dataset_layout.cpp
  src/image_helpers.cpp
  src/tool_logic.cpp
)
target_include_directories(${PROJECT_NAME}_tools PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# 用 plain 签名（不加 PUBLIC 关键字）：ament_target_dependencies 内部也用 plain 签名，
# 同一个 target 混用两种签名会被 CMake 直接拒绝。
target_link_libraries(${PROJECT_NAME}_tools
  yaml-cpp
  ${OpenCV_LIBS}
)
target_include_directories(${PROJECT_NAME}_tools PUBLIC ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(${PROJECT_NAME}_tools
  rclcpp sensor_msgs nav_msgs geometry_msgs builtin_interfaces tf2_ros nvwa_facts
)

# ---------------------------------------------------------------------------
# 五个现场工具（名字与 Python 版的 console_scripts 完全一致，
# `ros2 run nvwa_br_bringup <name>` 的用法保持不变）
# ---------------------------------------------------------------------------
add_executable(calib_intrinsics src/calib_intrinsics_main.cpp)
target_link_libraries(calib_intrinsics ${PROJECT_NAME}_tools)

add_executable(calib_extrinsics src/calib_extrinsics_main.cpp)
target_link_libraries(calib_extrinsics ${PROJECT_NAME}_tools)

add_executable(calib_color src/calib_color_main.cpp)
target_link_libraries(calib_color ${PROJECT_NAME}_tools)

add_executable(collect_dataset src/collect_dataset_main.cpp)
target_link_libraries(collect_dataset ${PROJECT_NAME}_tools)

add_executable(fake_odom src/fake_odom_main.cpp)
target_link_libraries(fake_odom ${PROJECT_NAME}_tools)

# DESTINATION lib/${PROJECT_NAME}：与 ament_python 的 script_dir 一致，
# 这样 `ros2 run` 与既有 launch/文档里的写法都不用改。
install(TARGETS
    calib_intrinsics calib_extrinsics calib_color collect_dataset fake_odom
  DESTINATION lib/${PROJECT_NAME}
)

# launch 与 config 仍是 Python/纯数据：ROS 2 的 launch 文件本来就是 Python，
# 这里只把 Node(executable=...) 指到上面这五个 C++ 可执行文件。
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Unified read-only status + CAMERA_ONLY automatic bench scanning.
install(PROGRAMS scripts/nvwa_vision_status.py
  DESTINATION lib/${PROJECT_NAME} RENAME nvwa_vision_status)
install(PROGRAMS scripts/nvwa_auto_scan.py
  DESTINATION lib/${PROJECT_NAME} RENAME nvwa_auto_scan)

message(STATUS "nvwa_br_bringup: OpenCV ${OpenCV_VERSION}（${OpenCV_DIR}）")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # 单键解析 / 判据措辞 / YAML 片段落盘 / 参数解析
  ament_add_gtest(test_script_util test/test_script_util.cpp)
  target_link_libraries(test_script_util ${PROJECT_NAME}_tools)

  # 数据集目录命名 / meta.yaml 字段拼装 / frames.csv / .npy 头
  ament_add_gtest(test_dataset_layout test/test_dataset_layout.cpp)
  target_link_libraries(test_dataset_layout ${PROJECT_NAME}_tools)

  # 深度单位换算与图像封装（mm/m 混用是采集数据报废的头号原因）
  ament_add_gtest(test_image_helpers test/test_image_helpers.cpp)
  target_link_libraries(test_image_helpers ${PROJECT_NAME}_tools)

  # 标定判据与解算的往返自洽性（沿用 Python 版单测的关键断言）
  ament_add_gtest(test_calibration_parity test/test_calibration_parity.cpp)
  target_link_libraries(test_calibration_parity ${PROJECT_NAME}_tools)
endif()

ament_package()
