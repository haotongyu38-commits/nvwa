#!/usr/bin/env bash
set -Eeuo pipefail
cd "$(dirname "$0")/.."

# ROS 2 setup scripts may reference unset trace variables; source safely under nounset.
set +u
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-21}"

base=/data/workspace/nvwa_update/r9/runs
pose="${POSE_ENGINE:-$base/r9_pose_v1_5_ft/weights/best.engine}"
seg="${SEG_ENGINE:-$base/r9_seg_v1_5_ft/weights/best.engine}"
export B53_MODE="${B53_MODE:-box}"
[[ "$B53_MODE" == box || "$B53_MODE" == camera ]] || { echo "B53_MODE must be box or camera"; exit 2; }
ros2 pkg prefix realsense2_camera >/dev/null
if [[ "$B53_MODE" == box ]]; then
  for f in "$pose" "$seg"; do
    test -r "$f" || { echo "[B53] Missing TensorRT engine: $f"; exit 1; }
  done
  test -x install/nvwa_br_tensorrt/lib/nvwa_br_tensorrt/br_tensorrt_box_pipeline || {
    echo "[B53] Paired pipeline executable missing. Rebuild BR first."; exit 1;
  }
fi
python3 -c 'import cv2, numpy, rclpy; from nvwa_interfaces.msg import CuboidKeypoints'

# Pose and Seg share one acquired frame and one CPU preprocessing result.
# The D455 depth stream is intentionally disabled during Box-only validation:
# no current Box model consumes depth. Set B53_ENABLE_DEPTH=1 when testing RGB-D.
camera_args=(
  camera_namespace:=br camera_name:=wrist
  enable_color:=true enable_infra:=false
  enable_sync:=false rgb_camera.color_profile:=1280x720x30
  enable_depth:=false align_depth.enable:=false
)
if [[ "${B53_ENABLE_DEPTH:-0}" == "1" ]]; then
  camera_args+=(
    enable_depth:=true enable_sync:=true align_depth.enable:=true
    depth_module.depth_profile:=848x480x30
  )
fi

pids=()
declare -A child_names=()
cleanup() {
  trap - EXIT INT TERM
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done
  sleep 1
  for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
  wait || true
}
start() {
  local name="$1"
  shift
  setsid "$@" &
  local pid=$!
  pids+=("$pid")
  child_names["$pid"]="$name"
  echo "[B53] Started $name (pid=$pid)"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "[B53] Starting D455 color stream and paired TensorRT Pose+Seg pipeline"
echo "[B53] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "[B53] Pose engine: $pose"
echo "[B53] Seg engine:  $seg"
echo "[B53] Depth enabled: ${B53_ENABLE_DEPTH:-0}"

start camera ros2 launch realsense2_camera rs_launch.py "${camera_args[@]}"
# Keep automatic exposure, but request constant frame rate where supported.
# This service call is bounded and does not change system configuration.
if [[ "${B53_FIXED_CAMERA_FPS:-1}" == 1 ]]; then
  if timeout 12s ros2 param set /br/wrist rgb_camera.auto_exposure_priority false; then
    echo "[B53] Auto exposure priority disabled (fixed FPS requested)"
  else
    echo "[B53] Camera option unavailable or service timed out; continuing"
  fi
fi
if [[ "$B53_MODE" == box ]]; then
start inference ros2 run nvwa_br_tensorrt br_tensorrt_box_pipeline --ros-args \
  -p image_topic:=/br/wrist/color/image_raw \
  -p debug_image_topic:=/br/vision/debug/image \
  -p pose_engine_path:="$pose" \
  -p seg_engine_path:="$seg" \
  -p pose_confidence:=0.5 \
  -p seg_confidence:=0.5 \
  -p max_frame_age_s:=0.25 \
  -p preprocess_threads:=${B53_PREPROCESS_THREADS:-4} \
  -p publish_debug_image:=false
fi

# One raw-image subscription in the viewer, no duplicated full-resolution debug topic.
# Exit and clean up if the camera, inference process, or GUI exits.
start viewer python3 -u scripts/b53_view.py
# Report the original exit before the EXIT trap stops the other children.
# Bash 5.1 (Ubuntu 22.04) supports wait -n -p.
ended=""
rc=0
wait -n -p ended "${pids[@]}" || rc=$?
name="unknown"
if [[ -n "${ended:-}" ]]; then
  name="${child_names[$ended]:-unknown}"
fi
echo "[B53] First child exited: $name (pid=${ended:-unknown}, code=$rc)" >&2
if [[ "$name" != viewer && "$rc" == 0 ]]; then rc=1; fi
exit "$rc"
