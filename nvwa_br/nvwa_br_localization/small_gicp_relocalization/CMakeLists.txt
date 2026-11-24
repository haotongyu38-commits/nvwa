cmake_minimum_required(VERSION 3.11)
project(small_gicp_relocalization)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
# add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
ament_auto_find_build_dependencies()

# Add small_gicp dependency

#include(FetchContent)
#fetchcontent_declare(
#  small_gicp
#  GIT_REPOSITORY https://github.com/koide3/small_gicp.git
#  GIT_TAG "master"
#)
#fetchcontent_makeavailable(small_gicp)

find_package(small_gicp REQUIRED)

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/small_gicp_relocalization.cpp
)

ament_target_dependencies(${PROJECT_NAME} rclcpp diagnostic_msgs)
target_link_libraries(${PROJECT_NAME} OpenMP::OpenMP_CXX small_gicp)

# 组件形式（供 nav2_container 组合加载，保持原有行为）
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_relocalization::SmallGicpRelocalizationNode
  EXECUTABLE ${PROJECT_NAME}_component
)

# 独立可执行文件：多线程执行器入口（launch 里的 small_gicp_relocalization_node）
ament_auto_add_executable(${PROJECT_NAME}_node
  src/small_gicp_relocalization_node.cpp
)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME})
install(
  TARGETS ${PROJECT_NAME}_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  set(ament_cmake_clang_tidy_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-tidy")
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
  launch
)
