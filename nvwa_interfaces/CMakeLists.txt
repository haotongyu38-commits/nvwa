cmake_minimum_required(VERSION 3.8)
project(nvwa_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# 统一接口包：**一份包，两套来源**
#   1) 世界模型与结构化事实（塔状态/事件/定位健康/Logo 角点）—— 来自 BR 世界模型实现；
#   2) R7 视觉事实与伺服（blocks / towers / world_state / events / RequestScan）—— 来自 R7 迁移。
# 两套消息名不冲突，但**必须放在同一个包**：colcon 不允许两个同名包，
# 拆成两份会让下游 find_package(nvwa_interfaces) 随机命中其一，且消息类型不兼容。
rosidl_generate_interfaces(${PROJECT_NAME}
  # --- 世界模型与结构化事实 ---
  "msg/TowerState.msg"
  "msg/TowerEvent.msg"
  "msg/FeatureObservation.msg"
  "msg/LocalizationHealth.msg"
  "msg/LogoCorners.msg"
  "msg/CuboidKeypoints.msg"
  # --- R7 视觉事实 ---
  "msg/StoneObservation.msg"
  "msg/StoneObservationArray.msg"
  "msg/StoneDetection.msg"
  "msg/StoneDetectionArray.msg"
  "msg/FlipPlan.msg"
  "msg/Block.msg"
  "msg/BlockArray.msg"
  "msg/Tower.msg"
  "msg/TowerArray.msg"
  "msg/SlotRecord.msg"
  "msg/SlotRecordArray.msg"
  "msg/VisionEvent.msg"
  "msg/VisionEventArray.msg"
  "msg/LogoOffset.msg"
  "msg/ServoVelocity.msg"
  "msg/CuboidEdge3D.msg"
  "msg/CuboidObservation.msg"
  "msg/EdgePairError.msg"
  "msg/LayerAlignment.msg"
  "msg/TopOrientation.msg"
  "msg/TowerAffiliation.msg"
  "msg/RelativeTargetPose.msg"
  "msg/LogoPoseStatus.msg"
  "msg/ColorCandidateDebug.msg"
  "msg/ColorCandidateDebugArray.msg"
  "msg/VisionDiagnostic.msg"
  "msg/VisionDiagnosticArray.msg"
  "msg/VisionInputRate.msg"
  # --- 塔顶视觉语义 / 任务调度 / Nav2 适配（远端新增）---
  "msg/CuboidPose.msg"
  "msg/MissionAck.msg"
  "msg/MissionCheckpoint.msg"
  "msg/MissionDirective.msg"
  "msg/NavigationOutcome.msg"
  "msg/NavigationTarget.msg"
  "msg/TopFaceObservation.msg"

  # --- 服务与动作 ---
  "srv/RequestScan.srv"
  "action/AlignToTarget.action"
  "action/PlaceLayer.action"
  "action/VisualAlign.action"
  "action/RequestOperation.action"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs action_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
