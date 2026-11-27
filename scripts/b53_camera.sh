#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-21}"
base=/data/workspace/nvwa_update/r9/runs
pose="${POSE_ENGINE:-$base/r9_pose_v1_5_ft/weights/best.engine}"
seg="${SEG_ENGINE:-$base/r9_seg_v1_5_ft/weights/best.engine}"
for f in "$pose" "$seg"; do test -r "$f" || { echo "Missing engine: $f"; exit 1; }; done
python3 -c 'import cv2, numpy, rclpy; from nvwa_interfaces.msg import CuboidKeypoints'
ros2 pkg prefix realsense2_camera >/dev/null
pids=()
cleanup(){ trap - EXIT INT TERM; for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done; sleep 1; for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done; wait || true; }
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start(){ setsid "$@" & pids+=("$!"); }
start ros2 launch realsense2_camera rs_launch.py camera_namespace:=br camera_name:=wrist enable_color:=true enable_depth:=true enable_sync:=true align_depth.enable:=true
start ros2 run nvwa_br_tensorrt br_tensorrt_pose --ros-args -p engine_path:="$pose" -p image_topic:=/br/wrist/color/image_raw -p confidence:=0.5
start ros2 run nvwa_br_tensorrt br_tensorrt_seg --ros-args -p engine_path:="$seg" -p image_topic:=/br/wrist/color/image_raw -p optical_frame:=wrist_color_optical_frame -p input_tensor:=images -p detection_tensor:=output0 -p prototype_tensor:=output1 -p 'class_names:=[block350_red,block350_blue,top200]' -p mask_coefficients:=32 -p pixel_grid:=raw_color
python3 scripts/b53_view.py
