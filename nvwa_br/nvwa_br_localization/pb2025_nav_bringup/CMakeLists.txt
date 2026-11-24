cmake_minimum_required(VERSION 3.8)
project(pb2025_nav_bringup)

find_package(ament_cmake_auto REQUIRED)

if(BUILD_TESTING)
find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_cpplint
    ament_cmake_flake8
  )
  ament_lint_auto_find_test_dependencies()
endif()

# 先验点云（约 430 MB）**不入库**：git 里没有 pcd/ 目录，装它会直接失败。
# 数据实际位置见 data/prior_maps/（已 gitignore），由 launch 参数注入路径。
set(_share_dirs launch map config behavior_trees rviz)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/pcd")
  list(APPEND _share_dirs pcd)
else()
  message(STATUS "pcd/ 不存在：先验点云由 data/prior_maps/ 提供（不入库）")
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  ${_share_dirs}
)
