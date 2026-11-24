#!/usr/bin/env bash
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$HERE/common.sh"
load_env "$NVWA_ROOT/configs/deployment/br.env"
MODE="${1:-vision}"
load_ros
source "$HERE/deployment_checks.sh"
check_role_domain br
ENGINE="${NVWA_BR_ENGINE:-$NVWA_ROOT/models/br/tower_pose/best.engine}"
IMAGE_TOPIC="${NVWA_BR_IMAGE_TOPIC:-/br/camera/color/image_raw}"
cd "$NVWA_ROOT"
if [[ "$MODE" == "mission" ]];then
  exec ros2 launch nvwa_br_mission br_mission_control.launch.xml enable_navigation:=false
fi
if [[ "$MODE" != "vision" ]];then
  echo "Usage: $0 [vision|mission]; mission always disables motion" >&2;exit 2
fi
require_file "$ENGINE"
check_optional_hash "$ENGINE.sha256"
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
  if [[ "${NVWA_BR_ENABLE_LOGO:-false}" != false || "${NVWA_BR_ENABLE_MUSTIKA:-false}" != false ]];then
    echo "Optional detector launch requires a camera hub profile; use explicit ROS launch for external topics" >&2;exit 2
  fi
  exec ros2 launch nvwa_br_pose_fusion br_vision_pipeline.launch.xml \
    engine_path:="$ENGINE" image_topic:="$IMAGE_TOPIC" enable_world:=false
fi
require_file "$CAMERA_YAML"
check_bool "${NVWA_BR_ENABLE_LOGO:-false}"
check_bool "${NVWA_BR_ENABLE_MUSTIKA:-false}"
LOGO_ARGS=()
if [[ "${NVWA_BR_ENABLE_LOGO:-false}" == true ]];then
  LOGO_ENGINE="${NVWA_BR_LOGO_ENGINE:-$NVWA_ROOT/models/br/meic_logo/best.engine}"
  [[ -s "$LOGO_ENGINE" && -x "$NVWA_ROOT/install/nvwa_br_tensorrt/lib/nvwa_br_tensorrt/br_tensorrt_logo" ]] || {
    echo "Missing Logo engine or BR Logo binary; export and build first" >&2;exit 1;
  }
  check_optional_hash "$LOGO_ENGINE.sha256"
  LOGO_ARGS=(enable_logo:=true logo_engine_path:="$LOGO_ENGINE"
    logo_image_topic:="${NVWA_BR_LOGO_IMAGE_TOPIC:-/br/camera/color/image_raw}"
    logo_camera_info_topic:="${NVWA_BR_LOGO_INFO_TOPIC:-/br/camera/color/camera_info}")
fi
MUSTIKA_ARGS=()
if [[ "${NVWA_BR_ENABLE_MUSTIKA:-false}" == true ]];then
  BALL_ENGINE="${NVWA_BR_MUSTIKA_ENGINE:-$NVWA_ROOT/models/br/mustika/best.engine}"
  require_file "$BALL_ENGINE"
  check_optional_hash "$BALL_ENGINE.sha256"
  require_exec "$NVWA_ROOT/install/nvwa_br_tensorrt/lib/nvwa_br_tensorrt/br_tensorrt_mustika"
  require_exec "$NVWA_ROOT/install/nvwa_br_pose_fusion/lib/nvwa_br_pose_fusion/br_mustika_pose"
  check_radius "${NVWA_BR_MUSTIKA_RADIUS_M:-}"
  MUSTIKA_ARGS=(enable_mustika:=true mustika_engine_path:="$BALL_ENGINE" mustika_radius_m:="$NVWA_BR_MUSTIKA_RADIUS_M")
fi
exec ros2 launch nvwa_br_camera_flex br_camera_vision.launch.xml \
  engine_path:="$ENGINE" cameras_yaml:="$CAMERA_YAML" "${LOGO_ARGS[@]}" "${MUSTIKA_ARGS[@]}" preferred_camera_id:="${NVWA_BR_PREFERRED_CAMERA_ID:-}"
