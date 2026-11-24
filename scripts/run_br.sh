#!/usr/bin/env bash
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$HERE/common.sh"
load_env "$NVWA_ROOT/configs/deployment/br.env"
MODE="${1:-vision}"
load_ros
ENGINE="${NVWA_BR_ENGINE:-$NVWA_ROOT/models/br/tower_pose/best.engine}"
IMAGE_TOPIC="${NVWA_BR_IMAGE_TOPIC:-/br/camera/color/image_raw}"
cd "$NVWA_ROOT"
if [[ "$MODE" == "mission" ]];then
  exec ros2 launch nvwa_br_mission br_mission_control.launch.xml enable_navigation:=false
fi
if [[ "$MODE" != "vision" ]];then
  echo "Usage: $0 [vision|mission]; mission always disables motion" >&2;exit 2
fi
if [[ ! -s "$ENGINE" ]];then echo "Missing BR TensorRT engine: $ENGINE" >&2;exit 1;fi
if [[ ! -x "$NVWA_ROOT/install/nvwa_br_tensorrt/lib/nvwa_br_tensorrt/br_tensorrt_pose" ]];then
  echo "Missing TensorRT C++ binary; run scripts/build.sh br on NVIDIA BR PC" >&2;exit 1
fi
PROFILE="${NVWA_BR_CAMERA_PROFILE:-dual_rgbd}"
case "$PROFILE" in
  dual_rgbd) CAMERA_YAML="$NVWA_ROOT/configs/cameras/br_dual_rgbd.yaml";;
  rgbd_multi_usb) CAMERA_YAML="$NVWA_ROOT/configs/cameras/br_rgbd_multi_usb.yaml";;
  disabled) CAMERA_YAML="";;
  *) echo "Unknown camera profile: $PROFILE" >&2;exit 2;;
esac
if [[ "$PROFILE" == disabled ]];then
  exec ros2 launch nvwa_br_pose_fusion br_vision_pipeline.launch.xml \
    engine_path:="$ENGINE" image_topic:="$IMAGE_TOPIC" enable_world:=false
fi
exec ros2 launch nvwa_br_camera_flex br_camera_vision.launch.xml \
  engine_path:="$ENGINE" cameras_yaml:="$CAMERA_YAML"
