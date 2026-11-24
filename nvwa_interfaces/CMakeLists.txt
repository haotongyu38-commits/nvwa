cmake_minimum_required(VERSION 3.8)
project(nvwa_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
 "msg/TrDetection.msg"
 "msg/TrDetections.msg"
 "msg/TowerLayerMeasurement.msg"
 "msg/TowerViewCoverage.msg"
 "msg/TowerLayerEvidenceArray.msg"
 "msg/TowerClearanceEvidence.msg"
 "msg/EightTowerWorld.msg"
 "msg/TowerEvent.msg"
 "msg/TowerState.msg"
 "msg/TowerBuildTarget.msg"
 "msg/TowerBuildCompletion.msg"
 "msg/FeatureObservation.msg"
 "msg/LocalizationHealth.msg"
 "msg/LogoCorners.msg"
 "msg/LogoAlignment.msg"
 "msg/LogoDetection.msg"
 "msg/MustikaDetection.msg"
 "msg/MustikaPose.msg"
 "msg/MustikaTask.msg"
 "msg/MustikaStageFeedback.msg"
 "msg/MustikaPlacementEvidence.msg"
 "msg/MustikaStageStatus.msg"
 "msg/CuboidKeypoints.msg"
 "msg/CuboidPose.msg"
 "msg/DualCameraPose.msg"
 "msg/MissionCandidate.msg"
 "msg/MissionCandidateBatch.msg"
 "msg/MaterialPlan.msg"
 "msg/MaterialTargetRegion.msg"
 "msg/MaterialTargetAlignment.msg"
 "msg/MaterialStageFeedback.msg"
 "msg/MaterialPlacementEvidence.msg"
 "msg/MaterialStageStatus.msg"
 "msg/MainTaskFeedback.msg"
 "msg/MainTaskStatus.msg"
 "msg/MissionDirective.msg"
 "msg/MissionAck.msg"
 "msg/MissionCheckpoint.msg"
 "msg/TopFaceObservation.msg"
 "msg/TopFlipCandidate.msg"
 "msg/TopFlipPlan.msg"
 "msg/FlipStageStatus.msg"
 "msg/FlipStageFeedback.msg"
 "msg/NavigationTarget.msg"
 "msg/NavigationOutcome.msg"
 "msg/TowerVerificationEvidence.msg"
 "msg/ControllerCommand.msg"
 "msg/ControllerFeedback.msg"
 "action/VisualAlign.action"
 "action/RequestOperation.action"
 DEPENDENCIES std_msgs geometry_msgs sensor_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
