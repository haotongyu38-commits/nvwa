cmake_minimum_required(VERSION 3.8)
project(nvwa_lidar_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
# gen_robot_urdf.py 既作为可执行安装（命令行用），也随 share 一起安装（launch 里 import 用）。
install(DIRECTORY scripts DESTINATION share/${PROJECT_NAME})
install(FILES scripts/gen_robot_urdf.py DESTINATION share/${PROJECT_NAME}/launch)
# 雷达切换：profile 解析模块要能被 launch 直接 import（与 gen_robot_urdf.py 同法）；
# 两个脚本同时装成可执行，方便 `ros2 run nvwa_lidar_bringup lidar_netcheck`。
install(FILES scripts/lidar_profile.py DESTINATION share/${PROJECT_NAME}/launch)
install(PROGRAMS scripts/lidar_profile.py scripts/lidar_netcheck.py
        DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/gen_robot_urdf.py DESTINATION lib/${PROJECT_NAME})
# 模型补全：为 URDF 里的可动关节发占位零位 joint_states，
# 否则轮子/云台/相机因为没有 TF 而在 RViz 里不显示。
install(PROGRAMS scripts/visual_joint_state_publisher.py
        DESTINATION lib/${PROJECT_NAME})

# ---------------------------------------------------------------------------
# Livox SDK2 运行时库（移植必需）
#
# vendored 的 livox_ros_driver2/CMakeLists.txt 只按**绝对路径**链接
#   Livox-SDK2/lib/<arch>/liblivox_lidar_sdk_shared.so
# 却从不 install 它。于是：
#   - 碰巧系统装过 Livox SDK 的机器（/usr/local/lib 有同名 .so）能跑；
#   - 干净机器上 `ros2 run livox_ros_driver2 livox_ros_driver2_node` 直接崩：
#       class_loader::LibraryLoadException
#       Could not load library dlopen error: liblivox_lidar_sdk_shared.so:
#       cannot open shared object file: No such file or directory
#       [ros2run]: Aborted
# 这是典型的"开发机能跑、干净检出必崩"。
#
# 按项目规则不改上游，改为由本包装一份，并由 lidar_driver.launch.py 把它
# 加进 LD_LIBRARY_PATH。
# ---------------------------------------------------------------------------
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(NVWA_LIVOX_SDK_ARCH arm64)
else()
  set(NVWA_LIVOX_SDK_ARCH amd64)
endif()
set(NVWA_LIVOX_SDK_SO
    "${CMAKE_CURRENT_SOURCE_DIR}/../livox_ros_driver2/Livox-SDK2/lib/${NVWA_LIVOX_SDK_ARCH}/liblivox_lidar_sdk_shared.so")
if(EXISTS "${NVWA_LIVOX_SDK_SO}")
  # 装到 lib/（不是 lib/<包名>/），与 ament 为 CMake 包生成的
  # LD_LIBRARY_PATH 条目前缀一致。
  install(FILES "${NVWA_LIVOX_SDK_SO}" DESTINATION lib)
  message(STATUS "nvwa_lidar_bringup: 已安装 Livox SDK2 运行时库 (${NVWA_LIVOX_SDK_ARCH})")
else()
  message(WARNING
    "nvwa_lidar_bringup: 找不到 ${NVWA_LIVOX_SDK_SO}；"
    "运行时 livox_ros_driver2_node 可能 dlopen 失败。"
    "arm64 机器先跑 scripts/setup_livox_sdk.sh 生成该库。")
endif()

ament_package()
