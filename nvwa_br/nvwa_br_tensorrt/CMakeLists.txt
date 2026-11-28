cmake_minimum_required(VERSION 3.16)
project(nvwa_br_tensorrt)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# Avoid unoptimized per-pixel preprocessing and mask decoding on BR.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nvwa_interfaces REQUIRED)
find_package(nvwa_common REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d highgui OPTIONAL_COMPONENTS freetype)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(diagnostic_msgs REQUIRED)
add_executable(br_b54_live src/b54_live_node.cpp)
ament_target_dependencies(br_b54_live rclcpp sensor_msgs)
target_link_libraries(br_b54_live ${OpenCV_LIBS} Eigen3::Eigen Threads::Threads)
if(OpenCV_freetype_FOUND OR TARGET opencv_freetype)
  target_compile_definitions(br_b54_live PRIVATE B54_FREETYPE)
endif()
install(TARGETS br_b54_live DESTINATION lib/${PROJECT_NAME})
add_executable(br_vision_mode_router src/vision_mode_router.cpp)
ament_target_dependencies(br_vision_mode_router rclcpp rcl_interfaces sensor_msgs diagnostic_msgs nvwa_common)
install(TARGETS br_vision_mode_router DESTINATION lib/${PROJECT_NAME})
# Deliberately optional on CPU-only CI. BR hardware must enable this explicitly.
option(NVWA_BUILD_TENSORRT "Build TensorRT 10 GPU inference executable" OFF)
if(NVWA_BUILD_TENSORRT)
  find_package(CUDAToolkit REQUIRED)
  set(TENSORRT_ROOT "" CACHE PATH "TensorRT installation prefix")
  find_path(TENSORRT_INCLUDE_DIR NvInfer.h
    HINTS
      ${TENSORRT_ROOT}/include
      /usr/local/TensorRT-10.13.2.6/include
      /usr/local/include
      /usr/include
    REQUIRED)
  find_library(TENSORRT_LIBRARY nvinfer
    HINTS
      ${TENSORRT_ROOT}/lib
      ${TENSORRT_ROOT}/lib64
      /usr/local/TensorRT-10.13.2.6/lib
      /usr/local/lib
      /usr/local/lib64
    REQUIRED)
  add_executable(br_tensorrt_box_pipeline src/tensorrt_box_pipeline_node.cpp)
  target_include_directories(br_tensorrt_box_pipeline PRIVATE ${TENSORRT_INCLUDE_DIR})
  ament_target_dependencies(br_tensorrt_box_pipeline rclcpp sensor_msgs diagnostic_msgs nvwa_interfaces nvwa_common)
  target_link_libraries(br_tensorrt_box_pipeline
    ${TENSORRT_LIBRARY} CUDA::cudart Threads::Threads ${OpenCV_LIBS} Eigen3::Eigen)
  add_library(br_tensorrt_box_component SHARED src/tensorrt_box_pipeline_node.cpp)
  target_compile_definitions(br_tensorrt_box_component PRIVATE B53_COMPONENT_BUILD)
  target_include_directories(br_tensorrt_box_component PRIVATE ${TENSORRT_INCLUDE_DIR})
  ament_target_dependencies(br_tensorrt_box_component rclcpp rclcpp_components sensor_msgs diagnostic_msgs nvwa_interfaces nvwa_common)
  target_link_libraries(br_tensorrt_box_component ${TENSORRT_LIBRARY} CUDA::cudart Threads::Threads ${OpenCV_LIBS} Eigen3::Eigen)
  rclcpp_components_register_nodes(br_tensorrt_box_component "BoxPipeline")
  install(TARGETS br_tensorrt_box_component LIBRARY DESTINATION lib)
  add_executable(br_tensorrt_pose src/tensorrt_pose_node.cpp)
  target_include_directories(br_tensorrt_pose PRIVATE ${TENSORRT_INCLUDE_DIR})
  ament_target_dependencies(br_tensorrt_pose rclcpp sensor_msgs diagnostic_msgs nvwa_interfaces nvwa_common)
  target_link_libraries(br_tensorrt_pose
    ${TENSORRT_LIBRARY} CUDA::cudart Threads::Threads ${OpenCV_LIBS})
  add_executable(br_tensorrt_logo src/tensorrt_logo_node.cpp)
  target_include_directories(br_tensorrt_logo PRIVATE ${TENSORRT_INCLUDE_DIR})
  ament_target_dependencies(br_tensorrt_logo rclcpp sensor_msgs nvwa_interfaces nvwa_common)
  target_link_libraries(br_tensorrt_logo ${TENSORRT_LIBRARY} CUDA::cudart ${OpenCV_LIBS} Threads::Threads)
  add_executable(br_tensorrt_mustika src/tensorrt_mustika_node.cpp)
  target_include_directories(br_tensorrt_mustika PRIVATE ${TENSORRT_INCLUDE_DIR})
  ament_target_dependencies(br_tensorrt_mustika rclcpp sensor_msgs nvwa_interfaces nvwa_common)
  target_link_libraries(br_tensorrt_mustika ${TENSORRT_LIBRARY} CUDA::cudart ${OpenCV_LIBS} Threads::Threads)
  add_executable(br_tensorrt_led src/tensorrt_led_node.cpp)
  target_include_directories(br_tensorrt_led PRIVATE ${TENSORRT_INCLUDE_DIR})
  ament_target_dependencies(br_tensorrt_led rclcpp sensor_msgs diagnostic_msgs nvwa_interfaces nvwa_common)
  target_link_libraries(br_tensorrt_led ${TENSORRT_LIBRARY} CUDA::cudart ${OpenCV_LIBS} Threads::Threads)
  add_executable(br_tensorrt_seg src/tensorrt_seg_node.cpp)
  target_include_directories(br_tensorrt_seg PRIVATE ${TENSORRT_INCLUDE_DIR})
  ament_target_dependencies(br_tensorrt_seg rclcpp sensor_msgs diagnostic_msgs nvwa_interfaces nvwa_common)
  target_link_libraries(br_tensorrt_seg ${TENSORRT_LIBRARY} CUDA::cudart ${OpenCV_LIBS} Threads::Threads)
  install(TARGETS br_tensorrt_box_pipeline br_tensorrt_seg br_tensorrt_led br_tensorrt_mustika br_tensorrt_logo br_tensorrt_pose DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "nvwa_br_tensorrt: GPU executable DISABLED; set NVWA_BUILD_TENSORRT=ON on BR")
endif()
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
ament_package()
