#!/usr/bin/env bash
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$HERE/common.sh"
source "$HERE/deployment_checks.sh"
ROLE="${1:-}"
[[ "$ROLE" == br || "$ROLE" == tr ]] || die "Usage: $0 br|tr"
load_env "$NVWA_ROOT/configs/deployment/$ROLE.env"
load_ros
check_role_domain "$ROLE"
RUNS="${NVWA_MODEL_CHECK_RUNS:-20}"
[[ "$RUNS" =~ ^[1-9][0-9]{0,2}$ ]] && (( RUNS <= 200 )) || die "model check runs must be 1..200"
cd "$NVWA_ROOT"
# Use isolated local DDS for the short-lived self-check nodes.
export ROS_LOCALHOST_ONLY=1
probe(){
  local pkg="$1" exe="$2";shift 2
  require_exec "$NVWA_ROOT/install/$pkg/lib/$pkg/$exe"
  timeout 120s "$NVWA_ROOT/install/$pkg/lib/$pkg/$exe" --ros-args -p check_model_only:=true -p model_check_runs:="$RUNS" "$@"
}
br_probe(){
  local exe="$1" engine="$2"
  require_file "$engine"
  check_optional_hash "$engine.sha256"
  probe nvwa_br_tensorrt "$exe" -p engine_path:="$engine"
}
if [[ "$ROLE" == br ]];then
  command -v nvidia-smi >/dev/null || die "NVIDIA driver utility missing"
  nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader
  br_probe br_tensorrt_pose "${NVWA_BR_ENGINE:-$NVWA_ROOT/models/br/tower_pose/best.engine}"
  check_bool "${NVWA_BR_ENABLE_LOGO:-false}"
  check_bool "${NVWA_BR_ENABLE_MUSTIKA:-false}"
  if [[ "${NVWA_BR_ENABLE_LOGO:-false}" == true ]];then
    br_probe br_tensorrt_logo "${NVWA_BR_LOGO_ENGINE:-$NVWA_ROOT/models/br/meic_logo/best.engine}"
  fi
  if [[ "${NVWA_BR_ENABLE_MUSTIKA:-false}" == true ]];then
    check_radius "${NVWA_BR_MUSTIKA_RADIUS_M:-}"
    br_probe br_tensorrt_mustika "${NVWA_BR_MUSTIKA_ENGINE:-$NVWA_ROOT/models/br/mustika/best.engine}"
  fi
else
  MODEL="${NVWA_TR_MODEL:-$NVWA_ROOT/models/tr/vision/model.xml}"
  DEVICE="${NVWA_TR_DEVICE:-CPU}"
  CLASSES="${NVWA_TR_CLASSES:-1}"
  check_tr_model "$MODEL" "$DEVICE" "$CLASSES"
  probe nvwa_tr_openvino tr_openvino_detect -p model_xml:="$MODEL" -p device:=CPU -p class_count:="$CLASSES"
fi
echo "MODEL PREFLIGHT PASS ($ROLE); actual camera, accuracy and controller safety NOT tested"
