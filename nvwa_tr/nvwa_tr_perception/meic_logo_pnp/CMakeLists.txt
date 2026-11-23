cmake_minimum_required(VERSION 3.18)
project(meic_logo_pnp LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(OpenCV 4.8 REQUIRED COMPONENTS core imgproc imgcodecs dnn calib3d videoio)
find_package(yaml-cpp REQUIRED)
set(LOGO_YAML_TARGET yaml-cpp)
if(TARGET yaml-cpp::yaml-cpp)
  set(LOGO_YAML_TARGET yaml-cpp::yaml-cpp)
endif()
# Reuse pure geometry/Pose decoder/PnP implementations; no controller/serial node is linked.
set(SERVO_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/../nvwa_tr_servo")
add_library(meic_logo_pnp_core STATIC
  src/geometry.cpp src/inference.cpp src/logo_model.cpp
  ${SERVO_SOURCE}/src/geometry.cpp ${SERVO_SOURCE}/src/pose_decode.cpp
  ${SERVO_SOURCE}/src/yolo_postproc.cpp ${SERVO_SOURCE}/src/pose_pnp.cpp)
target_include_directories(meic_logo_pnp_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${SERVO_SOURCE}/include>
  $<INSTALL_INTERFACE:include> ${OpenCV_INCLUDE_DIRS})
target_link_libraries(meic_logo_pnp_core PUBLIC ${OpenCV_LIBS} ${LOGO_YAML_TARGET})
option(MEIC_LOGO_PNP_TENSORRT "Enable system TensorRT 10 / CUDA engine inference" OFF)
if(MEIC_LOGO_PNP_TENSORRT)
  find_package(CUDAToolkit REQUIRED)
  find_path(TRT_INCLUDE NvInfer.h HINTS $ENV{TENSORRT_ROOT}/include
    /usr/local/TensorRT-10.13.2.6/include REQUIRED)
  find_library(TRT_LIB nvinfer HINTS $ENV{TENSORRT_ROOT}/lib
    $ENV{TENSORRT_ROOT}/targets/x86_64-linux-gnu/lib /usr/local/TensorRT-10.13.2.6/targets/x86_64-linux-gnu/lib REQUIRED)
  find_library(TRT_PARSER nvonnxparser HINTS $ENV{TENSORRT_ROOT}/lib
    $ENV{TENSORRT_ROOT}/targets/x86_64-linux-gnu/lib /usr/local/TensorRT-10.13.2.6/targets/x86_64-linux-gnu/lib REQUIRED)
  find_library(TRT_PLUGIN nvinfer_plugin HINTS $ENV{TENSORRT_ROOT}/lib
    $ENV{TENSORRT_ROOT}/targets/x86_64-linux-gnu/lib /usr/local/TensorRT-10.13.2.6/targets/x86_64-linux-gnu/lib REQUIRED)
  target_sources(meic_logo_pnp_core PRIVATE ${SERVO_SOURCE}/src/trt.cpp)
  target_include_directories(meic_logo_pnp_core PRIVATE ${TRT_INCLUDE})
  target_compile_definitions(meic_logo_pnp_core PRIVATE MEIC_LOGO_PNP_TENSORRT=1)
  target_link_libraries(meic_logo_pnp_core PRIVATE ${TRT_LIB} ${TRT_PARSER} ${TRT_PLUGIN} CUDA::cudart)
  get_filename_component(TRT_LIB_DIR "${TRT_LIB}" DIRECTORY)
  set(CMAKE_INSTALL_RPATH "${TRT_LIB_DIR};${CUDAToolkit_LIBRARY_DIR}")
endif()
add_executable(logo_calibrate tools/calibrate_camera.cpp)
target_link_libraries(logo_calibrate PRIVATE meic_logo_pnp_core)
add_executable(logo_pnp src/main.cpp)
target_link_libraries(logo_pnp PRIVATE meic_logo_pnp_core)
option(MEIC_LOGO_PNP_HIGHGUI "Enable interactive --show window" OFF)
if(MEIC_LOGO_PNP_HIGHGUI)
  find_package(OpenCV 4.8 REQUIRED COMPONENTS highgui)
  target_compile_definitions(logo_pnp PRIVATE MEIC_LOGO_PNP_HIGHGUI=1)
  target_compile_definitions(logo_calibrate PRIVATE MEIC_LOGO_PNP_HIGHGUI=1)
  target_link_libraries(logo_calibrate PRIVATE ${OpenCV_LIBS})
  target_link_libraries(logo_pnp PRIVATE ${OpenCV_LIBS})
endif()
include(CTest)
if(BUILD_TESTING)
  add_executable(test_logo_pnp test/test_pipeline.cpp)
  target_link_libraries(test_logo_pnp PRIVATE meic_logo_pnp_core)
  target_compile_definitions(test_logo_pnp PRIVATE PACKAGE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(NAME logo_pnp_geometry_and_decode COMMAND test_logo_pnp)
  add_executable(test_subpixel test/test_subpixel.cpp)
  target_link_libraries(test_subpixel PRIVATE meic_logo_pnp_core)
  add_test(NAME logo_subpixel_refine COMMAND test_subpixel)

  # 近距离合成回归：15/20/30/40/60/100cm、倾斜离轴、边缘裁切、单点偏置、点表尺度不一致
  # logo 目标量纯逻辑层：JSON 结构 / 帧配对 / 速度有限性（P0-1、P0-4）
  find_package(Python3 COMPONENTS Interpreter)
  if(Python3_Interpreter_FOUND)
    add_test(NAME logo_control_logic
             COMMAND ${Python3_EXECUTABLE} -m pytest -q
                     ${CMAKE_CURRENT_SOURCE_DIR}/test/test_logo_control_logic.py)
    # 相机内参唯一来源 + 采集尺寸必须与标定一致（审查项 2）
    add_test(NAME camera_calibration
             COMMAND ${Python3_EXECUTABLE} -m pytest -q
                     ${CMAKE_CURRENT_SOURCE_DIR}/test/test_camera_calibration.py)
    # 后端互斥：TensorRT 与 CPU 只许起一个位姿节点（审查项 7）
    add_test(NAME launch_backend
             COMMAND ${Python3_EXECUTABLE} -m pytest -q
                     ${CMAKE_CURRENT_SOURCE_DIR}/test/test_launch_backend.py)
  endif()

  add_executable(test_near_field test/test_near_field.cpp)
  target_link_libraries(test_near_field PRIVATE meic_logo_pnp_core)
  add_test(NAME logo_pnp_near_field COMMAND test_near_field)

  add_executable(test_logo_model test/test_logo_model.cpp)
  target_link_libraries(test_logo_model PRIVATE meic_logo_pnp_core)
  target_compile_definitions(test_logo_model PRIVATE
    LOGO_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  add_test(NAME logo_model_yaml_and_builtin COMMAND test_logo_model)

  add_executable(test_logo_calibration test/test_calibration.cpp)
  target_link_libraries(test_logo_calibration PRIVATE meic_logo_pnp_core)
  set(CALIB_TEST_DIR "${CMAKE_CURRENT_BINARY_DIR}/calibration_test")
  add_test(NAME logo_calibration_generate COMMAND test_logo_calibration generate "${CALIB_TEST_DIR}")
  set_tests_properties(logo_calibration_generate PROPERTIES FIXTURES_SETUP checkerboard_images)
  add_test(NAME logo_calibration_solve COMMAND logo_calibrate --images "${CALIB_TEST_DIR}/board_*.png"
    --cols 9 --rows 6 --square-cm 2.5 --output "${CALIB_TEST_DIR}/camera.yaml")
  set_tests_properties(logo_calibration_solve PROPERTIES FIXTURES_REQUIRED checkerboard_images FIXTURES_SETUP camera_calibrated)
  add_test(NAME logo_calibration_verify COMMAND test_logo_calibration check "${CALIB_TEST_DIR}")
  set_tests_properties(logo_calibration_verify PROPERTIES FIXTURES_REQUIRED camera_calibrated)

endif()
find_package(ament_cmake QUIET)
option(MEIC_LOGO_PNP_ROS "Build ROS2 image/CameraInfo adapter" ${ament_cmake_FOUND})
if(MEIC_LOGO_PNP_ROS)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  add_executable(logo_pnp_node src/node.cpp)
  # Humble 的 ament_target_dependencies 用的是**非关键字**签名，
  # 和 target_link_libraries(... PRIVATE ...) 混用会报
  # "all-keyword or all-plain"，所以这里统一成非关键字。
  ament_target_dependencies(logo_pnp_node rclcpp sensor_msgs geometry_msgs std_msgs)
  target_link_libraries(logo_pnp_node meic_logo_pnp_core)
  install(TARGETS logo_pnp_node DESTINATION lib/${PROJECT_NAME})
endif()
install(TARGETS logo_pnp logo_calibrate RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS tools/export_pose.py scripts/logo_target_pub.py scripts/usb_camera_pub.py
        DESTINATION lib/${PROJECT_NAME})
# logo_control_logic 是 logo_target_pub 的纯逻辑层（无 ROS 依赖，可单测），
# 必须与脚本装在同一个目录，`from logo_control_logic import ...` 才找得到。
install(FILES scripts/logo_control_logic.py scripts/camera_calibration.py
        DESTINATION lib/${PROJECT_NAME})
if(ament_cmake_FOUND)
  ament_package()
endif()
