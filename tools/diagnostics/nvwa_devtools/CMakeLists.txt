cmake_minimum_required(VERSION 3.8)
project(nvwa_devtools CXX)

# -Wall -Wextra -Wpedantic + -Werror=return-type：本包是**离线工具包**，代码量小但会被
# 当成"参考实现"抄进其它包。零告警是这里能提供的最低保证；-Werror=return-type 尤其重要：
# 少一个 return 的分支会让"性能门禁"静默返回上一档的数字。
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

# 上游（都已定稿，本包不改它们的头文件）：
#   nvwa_facts —— 规则常量 / 事实类型 / 配置 / 终端面板
#   nvwa_br_perception_core   —— 六个算子 + O_transfer + 编排 + 视角规划 + 节拍账 + 预处理
find_package(nvwa_facts REQUIRED)
find_package(nvwa_br_perception_core REQUIRED)
find_package(yaml-cpp REQUIRED)

# OpenCV 只用到 core + imgproc（2D 连通域走 cv::connectedComponentsWithStats）。
# 本包自己不直接调用 OpenCV，但仍然**显式** find_package + 链接，理由有两个：
#   1. 保证进程里只有一份 OpenCV 4.10（/usr/local）。系统自带的 4.5.4 一旦混进来
#      （例如以后有人顺手加了 cv_bridge），图像相关的 ABI 冲突会以段错误的形式出现；
#   2. 性能门禁的 50 ms 预算是按"走 OpenCV 路径"定的，缺了这个依赖就该在**构建期**
#      失败，而不是运行期静默退化成"没有候选件"。
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# ---------------------------------------------------------------------------
# 逻辑库：四个模块（demo / profile / cli / scene_json），**不含 main**
#
# 为什么把实现做成库而不是"每个可执行文件一个源文件"：
# 单测要断言 demo 的结论、profile 的门禁、scene_json 的字段，这些函数必须可链接。
# 可执行文件的 main 由同一个源文件在 MEIC_VISION_DEVTOOLS_WITH_MAIN_<模块> 下定义，
# 这样"一个模块一个文件"的布局与"可链接的函数"两件事同时成立，不需要多出 4 个入口文件。
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME}
  src/demo.cpp
  src/profile.cpp
  src/cli.cpp
  src/scene_json.cpp
)
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}
  PUBLIC nvwa_facts::nvwa_facts nvwa_br_perception_core::nvwa_br_perception_core yaml-cpp
  PRIVATE ${OpenCV_LIBS}
)

# ---------------------------------------------------------------------------
# 四个可执行文件（名字与 Python 版的 console_scripts 完全一致）
#
# 安装到 lib/${PROJECT_NAME} 而不是 bin：`ros2 run` 只认 lib/<pkg>/ 下的名字，
# 改了位置就等于改了调用方式（现场脚本、文档、colcon.sh 全都要跟着改）。
# ---------------------------------------------------------------------------
set(DEVTOOLS_EXECUTABLES
  demo:meic_vision_demo
  profile:meic_vision_profile
  cli:meic_vision_cli
  scene_json:meic_vision_scene_json
)
foreach(entry ${DEVTOOLS_EXECUTABLES})
  string(REPLACE ":" ";" parts "${entry}")
  list(GET parts 0 module)
  list(GET parts 1 exe_name)
  string(TOUPPER "${module}" module_upper)
  add_executable(${exe_name} src/${module}.cpp)
  target_compile_definitions(${exe_name} PRIVATE
    MEIC_VISION_DEVTOOLS_WITH_MAIN_${module_upper}
  )
  target_link_libraries(${exe_name} ${PROJECT_NAME})
endforeach()

install(TARGETS
    meic_vision_demo
    meic_vision_profile
    meic_vision_cli
    meic_vision_scene_json
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

# ---------------------------------------------------------------------------
# 单测：性能门禁 + scene_json 字段 + 演示脚本结论
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_devtools test/test_devtools.cpp)
  target_link_libraries(test_devtools ${PROJECT_NAME})
endif()

ament_export_include_directories(include)
ament_export_dependencies(nvwa_facts nvwa_br_perception_core yaml-cpp)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
