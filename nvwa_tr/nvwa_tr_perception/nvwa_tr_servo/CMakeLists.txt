cmake_minimum_required(VERSION 3.8)
project(nvwa_tr_servo CXX)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nvwa_interfaces REQUIRED)
# 相机坐标系契约（光轴系 -> 车体系）与被控对象配置都在 common 里
find_package(nvwa_facts REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
# R3.1：按采集时刻查询 base_link <- camera_optical_frame
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)

# ---------------------------------------------------------------------------
# 可选：ONNX Runtime 后端（有 GPU 的那条路）
#
# OpenCV 4.10 官方包不带 CUDA，cv::dnn 用不了 GPU；要用 GPU 就走 ONNX Runtime 的
# CUDAExecutionProvider。头文件/库由 env/build_with_gpu.sh 自动定位
# （conda 的 onnxruntime-gpu + torch 自带的 nvidia 运行库），也可手动指定：
#
#   colcon build --packages-select nvwa_tr_servo \
#     --cmake-args -DMEIC_SERVO_ORT=ON \
#                  -DORT_INCLUDE_DIR=<onnxruntime/include> \
#                  -DORT_LIBRARY=<onnxruntime/capi/libonnxruntime.so> \
#                  -DORT_CUDA_LIB_DIRS="<onnxruntime/capi>;<nvidia/cudnn/lib>;<...>"
#
# 不开这个选项时，包只用 OpenCV DNN（CPU），其它功能一切照常。
# ---------------------------------------------------------------------------
option(MEIC_SERVO_ORT "编译 ONNX Runtime 推理后端（GPU 支持）" OFF)
find_package(OpenCV REQUIRED COMPONENTS core imgproc dnn imgcodecs calib3d)
if(OpenCV_VERSION VERSION_LESS 4.8)
  message(FATAL_ERROR
    "nvwa_tr_servo 需要 OpenCV >= 4.8(当前 ${OpenCV_VERSION}，路径 ${OpenCV_DIR}）。\n"
    "  系统 4.5.4 无法前向 YOLO11 ONNX。安装方法见 src/custom/control/nvwa_tr_servo/README.md。")
endif()

# ---------------------------------------------------------------------------
# 部署 GPU 后端：系统 TensorRT + CUDA（不使用 Conda）
#
# TensorRT engine 与 GPU 架构、驱动、TensorRT 版本有关，运行时由 C++ 节点放入用户
# cache；源码/安装目录只保存 ONNX。这样既不污染工作树，也不会在 ROS 环境中拉入
# conda 的 libonnxruntime/libcudnn。若系统没装 TensorRT，默认关闭，CPU 开发机仍能编。
# ---------------------------------------------------------------------------
set(_trt_default_root "/usr/local/TensorRT-10.13.2.6")
find_path(TENSORRT_INCLUDE_DIR NvInfer.h
  HINTS ${_trt_default_root}/include /usr/include /usr/local/include)
find_library(TENSORRT_LIBRARY nvinfer
  HINTS ${_trt_default_root}/targets/x86_64-linux-gnu/lib /usr/lib /usr/local/lib)
find_library(TENSORRT_ONNX_PARSER_LIBRARY nvonnxparser
  HINTS ${_trt_default_root}/targets/x86_64-linux-gnu/lib /usr/lib /usr/local/lib)
# initLibNvInferPlugins 在 libnvinfer_plugin 里（不在 libnvinfer 里，漏了会链接失败）
find_library(TENSORRT_PLUGIN_LIBRARY nvinfer_plugin
  HINTS ${_trt_default_root}/targets/x86_64-linux-gnu/lib /usr/lib /usr/local/lib)
find_path(CUDA_RUNTIME_INCLUDE_DIR cuda_runtime_api.h
  HINTS /usr/local/cuda/include /usr/include)
find_library(CUDA_RUNTIME_LIBRARY cudart
  HINTS /usr/local/cuda/lib64 /usr/local/cuda/targets/x86_64-linux/lib /usr/lib)
set(_meic_servo_tensorrt_found OFF)
if(TENSORRT_INCLUDE_DIR AND TENSORRT_LIBRARY AND TENSORRT_ONNX_PARSER_LIBRARY AND
   TENSORRT_PLUGIN_LIBRARY AND CUDA_RUNTIME_INCLUDE_DIR AND CUDA_RUNTIME_LIBRARY)
  set(_meic_servo_tensorrt_found ON)
endif()
option(MEIC_SERVO_TENSORRT "编译系统 TensorRT CUDA 推理后端" ${_meic_servo_tensorrt_found})
if(MEIC_SERVO_TENSORRT AND NOT _meic_servo_tensorrt_found)
  message(FATAL_ERROR
    "MEIC_SERVO_TENSORRT=ON 但找不到 TensorRT/CUDA。需要 NvInfer.h、libnvinfer、"
    "libnvonnxparser、cuda_runtime_api.h、libcudart；或设置 -DMEIC_SERVO_TENSORRT=OFF。")
endif()
# ---------------------------------------------------------------------------
# 核心库：不依赖 ROS 的纯计算（可脱离 rclcpp 单测）
#   pid / geometry / yolo_postproc / serial_protocol
# 图像处理与推理在节点侧，核心库只碰 std::vector/float
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME}_core
  src/pid.cpp
  src/geometry.cpp
  src/yolo_postproc.cpp
  src/serial_protocol.cpp
  src/logo_pose.cpp
  src/logo_pose_fact.cpp
  src/chassis_align.cpp
  # YOLO11 Pose 链路：Pose 解码 → logo 几何模型 → 平面 PnP → 双闭环控制律
  # 全部是纯计算（无 rclcpp），可以直接单测；ROS 收发留在 servo_node。
  src/servo_state.cpp
  src/pose_decode.cpp
  src/logo_model.cpp
  src/pose_pnp.cpp
  src/pose_transform.cpp
  src/relative_pose_message.cpp
  src/alignment_controller.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
# nvwa_facts 提供相机坐标系契约（camera_frame）等共享定义
ament_target_dependencies(${PROJECT_NAME}_core nvwa_facts nvwa_interfaces)
target_link_libraries(${PROJECT_NAME}_core ${OpenCV_LIBS} nvwa_facts::nvwa_facts)
# ---------------------------------------------------------------------------
# 节点
# ---------------------------------------------------------------------------
add_executable(logo_servo_node
  src/servo_node.cpp
  src/servo_config.cpp
  src/logo_detector.cpp
  src/serial_port.cpp
  src/usart.cpp
  src/trt.cpp
)
target_link_libraries(logo_servo_node
  ${PROJECT_NAME}_core
  yaml-cpp
  ${OpenCV_LIBS}
)
ament_target_dependencies(logo_servo_node tf2_ros tf2)
target_include_directories(logo_servo_node PRIVATE ${OpenCV_INCLUDE_DIRS})

if(MEIC_SERVO_TENSORRT)
  target_include_directories(logo_servo_node PRIVATE
    ${TENSORRT_INCLUDE_DIR} ${CUDA_RUNTIME_INCLUDE_DIR})
  target_compile_definitions(logo_servo_node PRIVATE MEIC_SERVO_HAVE_TENSORRT=1)
  target_link_libraries(logo_servo_node
    ${TENSORRT_LIBRARY} ${TENSORRT_ONNX_PARSER_LIBRARY} ${TENSORRT_PLUGIN_LIBRARY}
    ${CUDA_RUNTIME_LIBRARY})
  get_filename_component(_trt_lib_dir "${TENSORRT_LIBRARY}" DIRECTORY)
  get_filename_component(_cuda_lib_dir "${CUDA_RUNTIME_LIBRARY}" DIRECTORY)
  set_property(TARGET logo_servo_node APPEND PROPERTY INSTALL_RPATH
    "${_trt_lib_dir};${_cuda_lib_dir}")
  set_property(TARGET logo_servo_node APPEND PROPERTY BUILD_RPATH
    "${_trt_lib_dir};${_cuda_lib_dir}")
  # TensorRT 会在运行期 dlopen libnvinfer_builder_resource.so。普通 RUNPATH 对这种
  # 间接动态加载不总是可见；保留传统 RPATH 让 ros2 launch/systemd 也无需 LD_LIBRARY_PATH。
  target_link_options(logo_servo_node PRIVATE "-Wl,--disable-new-dtags")
  message(STATUS "nvwa_tr_servo: TensorRT CUDA 后端已启用（${TENSORRT_LIBRARY}）")
endif()

if(MEIC_SERVO_ORT)
  if(NOT ORT_INCLUDE_DIR OR NOT ORT_LIBRARY)
    message(FATAL_ERROR
      "MEIC_SERVO_ORT=ON 但缺少 ORT_INCLUDE_DIR / ORT_LIBRARY。"
      "请用 env/build_with_gpu.sh 构建，或手动指定这两个变量（见 CMakeLists 注释）")
  endif()
  # ORT 的 C++ 头把 API 版本编进 Ort::GetApi() 调用；若头文件比动态库新，
  # 程序会在第一个 Ort 对象构造时崩溃，而不是由 load() 返回错误。配置阶段先跑
  # 最小 C API 探针，禁止生成这种 ABI 不配的二进制。
  include(CheckCXXSourceRuns)
  set(CMAKE_REQUIRED_INCLUDES "${ORT_INCLUDE_DIR}")
  set(CMAKE_REQUIRED_LIBRARIES "${ORT_LIBRARY}")
  check_cxx_source_runs(
    "#include <onnxruntime_c_api.h>
     int main() {
       const OrtApiBase * base = OrtGetApiBase();
       return base != nullptr && base->GetApi(ORT_API_VERSION) != nullptr ? 0 : 1;
     }"
    MEIC_SERVO_ORT_ABI_COMPATIBLE)
  unset(CMAKE_REQUIRED_INCLUDES)
  unset(CMAKE_REQUIRED_LIBRARIES)
  if(NOT MEIC_SERVO_ORT_ABI_COMPATIBLE)
    message(FATAL_ERROR
      "ONNX Runtime 头文件与动态库 ABI 不兼容，拒绝生成会在启动时崩溃的二进制。\n"
      "请使用同一 ONNX Runtime 发布版本的 ORT_INCLUDE_DIR 与 ORT_LIBRARY，\n"
      "或以 -DMEIC_SERVO_ORT=OFF 构建稳定的 OpenCV CPU 后端。")
  endif()
  target_include_directories(logo_servo_node PRIVATE ${ORT_INCLUDE_DIR})
  target_compile_definitions(logo_servo_node PRIVATE MEIC_SERVO_HAVE_ORT=1)
  target_link_libraries(logo_servo_node ${ORT_LIBRARY})
  # 运行期需要 CUDA provider 与其依赖（cuDNN 等）：用 rpath 固定，避免依赖用户 shell 的
  # LD_LIBRARY_PATH（systemd / ros2 launch 起的进程不继承交互式环境）。
  if(ORT_CUDA_LIB_DIRS)
    string(REPLACE ";" "\\;" _ort_rpath "${ORT_CUDA_LIB_DIRS}")
    set_target_properties(logo_servo_node PROPERTIES
      INSTALL_RPATH "${ORT_CUDA_LIB_DIRS}"
      BUILD_RPATH "${ORT_CUDA_LIB_DIRS}")
    message(STATUS "nvwa_tr_servo: ONNX Runtime 后端已启用，rpath=${_ort_rpath}")
  else()
    message(STATUS "nvwa_tr_servo: ONNX Runtime 后端已启用（未给 CUDA 库目录）")
  endif()
endif()
message(STATUS "nvwa_tr_servo: OpenCV ${OpenCV_VERSION}（${OpenCV_DIR}）")
ament_target_dependencies(logo_servo_node
  rclcpp sensor_msgs geometry_msgs std_msgs nvwa_interfaces ament_index_cpp
)
message(STATUS "nvwa_tr_servo: OpenCV ${OpenCV_VERSION}（${OpenCV_DIR}）")

# 离线构建 TensorRT 引擎（部署时跑一次；节点启动只做反序列化）
add_executable(logo_build_engine
  tools/logo_build_engine.cpp
  src/trt.cpp
  src/geometry.cpp
  src/yolo_postproc.cpp
)
target_include_directories(logo_build_engine PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(logo_build_engine ${OpenCV_LIBS})
if(MEIC_SERVO_TENSORRT)
  target_include_directories(logo_build_engine PRIVATE
    ${TENSORRT_INCLUDE_DIR} ${CUDA_RUNTIME_INCLUDE_DIR})
  target_compile_definitions(logo_build_engine PRIVATE MEIC_SERVO_HAVE_TENSORRT=1)
  target_link_libraries(logo_build_engine
    ${TENSORRT_LIBRARY} ${TENSORRT_ONNX_PARSER_LIBRARY} ${TENSORRT_PLUGIN_LIBRARY}
    ${CUDA_RUNTIME_LIBRARY})
  target_link_options(logo_build_engine PRIVATE "-Wl,--disable-new-dtags")
  get_filename_component(_trt_lib_dir2 "${TENSORRT_LIBRARY}" DIRECTORY)
  get_filename_component(_cuda_lib_dir2 "${CUDA_RUNTIME_LIBRARY}" DIRECTORY)
  set_target_properties(logo_build_engine PROPERTIES
    INSTALL_RPATH "${_trt_lib_dir2};${_cuda_lib_dir2}"
    BUILD_RPATH "${_trt_lib_dir2};${_cuda_lib_dir2}")
endif()

# 后端基准/自检工具：对比 opencv-cpu / ort-cpu / ort-cuda 的真实耗时与生效后端
add_executable(logo_backend_bench
  tools/logo_backend_bench.cpp
  src/logo_detector.cpp
  src/geometry.cpp
  src/yolo_postproc.cpp
  src/trt.cpp
)
target_include_directories(logo_backend_bench PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(logo_backend_bench ${PROJECT_NAME}_core ${OpenCV_LIBS})
if(MEIC_SERVO_TENSORRT)
  target_include_directories(logo_backend_bench PRIVATE
    ${TENSORRT_INCLUDE_DIR} ${CUDA_RUNTIME_INCLUDE_DIR})
  target_compile_definitions(logo_backend_bench PRIVATE MEIC_SERVO_HAVE_TENSORRT=1)
  target_link_libraries(logo_backend_bench
    ${TENSORRT_LIBRARY} ${TENSORRT_ONNX_PARSER_LIBRARY} ${CUDA_RUNTIME_LIBRARY})
  set_property(TARGET logo_backend_bench APPEND PROPERTY INSTALL_RPATH
    "${_trt_lib_dir};${_cuda_lib_dir}")
  set_property(TARGET logo_backend_bench APPEND PROPERTY BUILD_RPATH
    "${_trt_lib_dir};${_cuda_lib_dir}")
  target_link_options(logo_backend_bench PRIVATE "-Wl,--disable-new-dtags")
endif()
if(MEIC_SERVO_TENSORRT)
  target_include_directories(logo_backend_bench PRIVATE
    ${TENSORRT_INCLUDE_DIR} ${CUDA_RUNTIME_INCLUDE_DIR})
  target_compile_definitions(logo_backend_bench PRIVATE MEIC_SERVO_HAVE_TENSORRT=1)
  target_link_libraries(logo_backend_bench
    ${TENSORRT_LIBRARY} ${TENSORRT_ONNX_PARSER_LIBRARY} ${TENSORRT_PLUGIN_LIBRARY}
    ${CUDA_RUNTIME_LIBRARY})
  target_link_options(logo_backend_bench PRIVATE "-Wl,--disable-new-dtags")
  get_filename_component(_trt_lib_dir3 "${TENSORRT_LIBRARY}" DIRECTORY)
  get_filename_component(_cuda_lib_dir3 "${CUDA_RUNTIME_LIBRARY}" DIRECTORY)
  set_target_properties(logo_backend_bench PROPERTIES
    INSTALL_RPATH "${_trt_lib_dir3};${_cuda_lib_dir3}"
    BUILD_RPATH "${_trt_lib_dir3};${_cuda_lib_dir3}")
endif()

if(MEIC_SERVO_ORT)
  target_include_directories(logo_backend_bench PRIVATE ${ORT_INCLUDE_DIR})
  target_compile_definitions(logo_backend_bench PRIVATE MEIC_SERVO_HAVE_ORT=1)
  target_link_libraries(logo_backend_bench ${ORT_LIBRARY})
  if(ORT_CUDA_LIB_DIRS)
    set_target_properties(logo_backend_bench PROPERTIES
      INSTALL_RPATH "${ORT_CUDA_LIB_DIRS}"
      BUILD_RPATH "${ORT_CUDA_LIB_DIRS}")
  endif()
endif()

install(TARGETS logo_servo_node logo_backend_bench logo_build_engine
  DESTINATION lib/${PROJECT_NAME}
)
# 模型是节点的运行时资产，不能只留在源码树。否则 `ros2 launch` 从 install/ 目录
# 启动时会找不到默认 logo_yolo.onnx，只能碰巧依赖当前工作目录。
install(DIRECTORY config launch models
  DESTINATION share/${PROJECT_NAME}
)
# ------单测：符号/边界/失败路径各一组--------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pid test/test_pid.cpp)
  target_link_libraries(test_pid ${PROJECT_NAME}_core)
  ament_add_gtest(test_geometry test/test_geometry.cpp)
  target_link_libraries(test_geometry ${PROJECT_NAME}_core)
  ament_add_gtest(test_yolo_postproc test/test_yolo_postproc.cpp)
  target_link_libraries(test_yolo_postproc ${PROJECT_NAME}_core)
  ament_add_gtest(test_serial_protocol test/test_serial_protocol.cpp)
  target_link_libraries(test_serial_protocol ${PROJECT_NAME}_core)

  ament_add_gtest(test_logo_pose test/test_logo_pose.cpp)
  target_link_libraries(test_logo_pose ${PROJECT_NAME}_core)

  # P0-04：logo 位姿的单一权威事实（禁止两个话题各算一遍）
  # R3.1.1：消息级回归（姿态不可观测时不许发单位矩阵）
  ament_add_gtest(test_relative_pose_message test/test_relative_pose_message.cpp)
  target_link_libraries(test_relative_pose_message ${PROJECT_NAME}_core)

  # R3.1：位姿向车体系的变换（TF 优先 / 采集时刻 / 不回退）
  ament_add_gtest(test_pose_transform test/test_pose_transform.cpp)
  target_link_libraries(test_pose_transform ${PROJECT_NAME}_core)

  ament_add_gtest(test_logo_pose_fact test/test_logo_pose_fact.cpp)
  target_link_libraries(test_logo_pose_fact ${PROJECT_NAME}_core)

  ament_add_gtest(test_chassis_align test/test_chassis_align.cpp)
  target_link_libraries(test_chassis_align ${PROJECT_NAME}_core)

  # ---- Pose 链路 ----
  ament_add_gtest(test_pose_decode test/test_pose_decode.cpp)
  target_link_libraries(test_pose_decode ${PROJECT_NAME}_core)
  ament_add_gtest(test_logo_model test/test_logo_model.cpp)
  target_link_libraries(test_logo_model ${PROJECT_NAME}_core)
  # PnP 需要真实的 cv::solvePnP/calib3d：这里连真 OpenCV，不用 mock
  ament_add_gtest(test_pose_pnp test/test_pose_pnp.cpp)
  target_link_libraries(test_pose_pnp ${PROJECT_NAME}_core ${OpenCV_LIBS})
  # 单点外点剔除：一个关键点偏了不该整帧判死，整体形状错位也不该被放过
  ament_add_gtest(test_logo_pnp_outlier test/test_logo_pnp_outlier.cpp)
  target_link_libraries(test_logo_pnp_outlier ${PROJECT_NAME}_core ${OpenCV_LIBS})
  ament_add_gtest(test_alignment_controller test/test_alignment_controller.cpp)
  target_link_libraries(test_alignment_controller ${PROJECT_NAME}_core)

  # 结构体直发：布局静态断言 + pty 回环（发送/接收/重同步）
  ament_add_gtest(test_usart test/test_usart.cpp src/usart.cpp)
  target_include_directories(test_usart PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  # 配置是上机前最后一道静态安全门：非法值必须拒绝，不能回退成看似可运行的默认值。
  # 真模型冒烟：需要 OpenCV>=4.8 与已部署的 ONNX；两者缺一即整条用例跳过（SKIP，不是 PASS）
  ament_add_gtest(test_logo_detector test/test_logo_detector.cpp
    src/logo_detector.cpp src/geometry.cpp src/yolo_postproc.cpp src/trt.cpp)
  target_include_directories(test_logo_detector PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_logo_detector ${PROJECT_NAME}_core ${OpenCV_LIBS})
  if(MEIC_SERVO_TENSORRT)
    target_include_directories(test_logo_detector PRIVATE
      ${TENSORRT_INCLUDE_DIR} ${CUDA_RUNTIME_INCLUDE_DIR})
    target_compile_definitions(test_logo_detector PRIVATE MEIC_SERVO_HAVE_TENSORRT=1)
    target_link_libraries(test_logo_detector
      ${TENSORRT_LIBRARY} ${TENSORRT_ONNX_PARSER_LIBRARY} ${TENSORRT_PLUGIN_LIBRARY}
      ${CUDA_RUNTIME_LIBRARY})
    target_link_options(test_logo_detector PRIVATE "-Wl,--disable-new-dtags")
  endif()
  if(MEIC_SERVO_TENSORRT)
    target_include_directories(test_logo_detector PRIVATE
      ${TENSORRT_INCLUDE_DIR} ${CUDA_RUNTIME_INCLUDE_DIR})
    target_compile_definitions(test_logo_detector PRIVATE MEIC_SERVO_HAVE_TENSORRT=1)
    target_link_libraries(test_logo_detector
      ${TENSORRT_LIBRARY} ${TENSORRT_ONNX_PARSER_LIBRARY} ${CUDA_RUNTIME_LIBRARY})
    set_property(TARGET test_logo_detector APPEND PROPERTY BUILD_RPATH
      "${_trt_lib_dir};${_cuda_lib_dir}")
    target_link_options(test_logo_detector PRIVATE "-Wl,--disable-new-dtags")
  endif()
  ament_add_gtest(test_servo_config test/test_servo_config.cpp src/servo_config.cpp)
  # servo_config 没有走 core 库，include 目录必须自己给
  target_include_directories(test_servo_config PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_servo_config yaml-cpp)
  ament_target_dependencies(test_servo_config ament_index_cpp)
endif()
ament_package()
