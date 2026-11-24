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

# 统一接口包：一份包，两套来源
#   1) 世界模型与结构化事实（塔状态/事件/定位健康/Logo 角点/多视角覆盖）—— BR 世界模型；
#   2) R7 视觉事实与伺服（blocks / towers / world_state / events / RequestScan）—— R7 迁移。
# 两套消息名不冲突，但必须放在同一个包：colcon 不允许两个同名接口包。
# C integration: union of A and B interface registrations; keep synchronized with source files.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Block.msg"
  "msg/BlockArray.msg"
  "msg/ColorCandidateDebug.msg"
  "msg/ColorCandidateDebugArray.msg"
  "msg/ControllerCommand.msg"
  "msg/ControllerFeedback.msg"
  "msg/CuboidEdge3D.msg"
  "msg/CuboidKeypoints.msg"
  "msg/CuboidObservation.msg"
  "msg/CuboidPose.msg"
  "msg/DualCameraPose.msg"
  "msg/EdgePairError.msg"
  "msg/EightTowerWorld.msg"
  "msg/FeatureObservation.msg"
  "msg/FlipPlan.msg"
  "msg/FlipStageFeedback.msg"
  "msg/FlipStageStatus.msg"
  "msg/LayerAlignment.msg"
  "msg/LocalizationHealth.msg"
  "msg/LogoAlignment.msg"
  "msg/LogoCorners.msg"
  "msg/LogoDetection.msg"
  "msg/LogoOffset.msg"
  "msg/LogoPoseStatus.msg"
  "msg/MainTaskFeedback.msg"
  "msg/MainTaskStatus.msg"
  "msg/MaterialPlacementEvidence.msg"
  "msg/MaterialPlan.msg"
  "msg/MaterialStageFeedback.msg"
  "msg/MaterialStageStatus.msg"
  "msg/MaterialTargetAlignment.msg"
  "msg/MaterialTargetRegion.msg"
  "msg/MissionAck.msg"
  "msg/MissionCandidate.msg"
  "msg/MissionCandidateBatch.msg"
  "msg/MissionCheckpoint.msg"
  "msg/MissionDirective.msg"
  "msg/MissionGoal.msg"
  "msg/MissionInventoryItem.msg"
  "msg/MissionPlanningSnapshot.msg"
  "msg/MustikaDetection.msg"
  "msg/MustikaPlacementEvidence.msg"
  "msg/MustikaPose.msg"
  "msg/MustikaStageFeedback.msg"
  "msg/MustikaStageStatus.msg"
  "msg/MustikaTask.msg"
  "msg/NavigationOutcome.msg"
  "msg/NavigationTarget.msg"
  "msg/RelativeTargetPose.msg"
  "msg/ServoVelocity.msg"
  "msg/SlotRecord.msg"
  "msg/SlotRecordArray.msg"
  "msg/StoneDetection.msg"
  "msg/StoneDetectionArray.msg"
  "msg/StoneObservation.msg"
  "msg/StoneObservationArray.msg"
  "msg/TopFaceObservation.msg"
  "msg/TopFlipCandidate.msg"
  "msg/TopFlipPlan.msg"
  "msg/TopOrientation.msg"
  "msg/Tower.msg"
  "msg/TowerAffiliation.msg"
  "msg/TowerArray.msg"
  "msg/TowerBuildCompletion.msg"
  "msg/TowerBuildTarget.msg"
  "msg/TowerClearanceEvidence.msg"
  "msg/TowerEvent.msg"
  "msg/TowerLayerEvidenceArray.msg"
  "msg/TowerLayerMeasurement.msg"
  "msg/TowerState.msg"
  "msg/TowerVerificationEvidence.msg"
  "msg/TowerViewCoverage.msg"
  "msg/TrDetection.msg"
  "msg/TrDetections.msg"
  "msg/VisionDiagnostic.msg"
  "msg/VisionDiagnosticArray.msg"
  "msg/VisionEvent.msg"
  "msg/VisionEventArray.msg"
  "msg/VisionInputRate.msg"
  "srv/RequestScan.srv"
  "action/AlignToTarget.action"
  "action/PlaceLayer.action"
  "action/RequestOperation.action"
  "action/VisualAlign.action"
  "msg/MaterialRecoveryStop.msg"
  "msg/MaterialRecoveryAdvice.msg"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs sensor_msgs action_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
