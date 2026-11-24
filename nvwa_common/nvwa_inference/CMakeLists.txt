cmake_minimum_required(VERSION 3.8)
project(nvwa_inference)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nvwa_geometry REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# 推理输入层：张量解码 + 对齐深度 ROI 反投影。header-only，不依赖 ROS/TensorRT，
# 便于用合成数据离线验证（真机 TensorRT 绑定在 nvwa_br_detector 里）。
add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
# ament_export_targets 导出的 imported target 带包名前缀，必须写全名
target_link_libraries(${PROJECT_NAME} INTERFACE Eigen3::Eigen nvwa_geometry::nvwa_geometry ${OpenCV_LIBS})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}_targets)
ament_export_targets(${PROJECT_NAME}_targets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 nvwa_geometry)

if(BUILD_TESTING)
  enable_testing()
  add_executable(nvwa_yolo_tests test/test_yolo_pose.cpp)
  target_link_libraries(nvwa_yolo_tests PRIVATE ${PROJECT_NAME})
  add_test(NAME nvwa_yolo_tests COMMAND nvwa_yolo_tests)

  add_executable(nvwa_rgbd_tests test/test_rgbd.cpp)
  target_link_libraries(nvwa_rgbd_tests PRIVATE ${PROJECT_NAME})
  add_test(NAME nvwa_rgbd_tests COMMAND nvwa_rgbd_tests)

  # 塔顶红蓝方向：透视矫正 + 颜色判决（纯 CV，不需要 ROS）
  add_executable(nvwa_top_face_tests test/test_top_face.cpp)
  target_link_libraries(nvwa_top_face_tests PRIVATE ${PROJECT_NAME})
  add_test(NAME nvwa_top_face_tests COMMAND nvwa_top_face_tests)
endif()

ament_package()
