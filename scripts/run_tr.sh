#!/usr/bin/env bash
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$HERE/common.sh"
load_env "$NVWA_ROOT/configs/deployment/tr.env"
load_ros
MODEL="${NVWA_TR_MODEL:-$NVWA_ROOT/models/tr/vision/model.xml}"
DEVICE="${NVWA_TR_DEVICE:-CPU}"
CLASSES="${NVWA_TR_CLASSES:-1}"
IMAGE_TOPIC="${NVWA_TR_IMAGE_TOPIC:-/tr/camera/image_raw}"
if [[ ! -s "$MODEL" ]];then echo "Missing TR OpenVINO model: $MODEL" >&2;exit 1;fi
if [[ ! -x "$NVWA_ROOT/install/nvwa_tr_openvino/lib/nvwa_tr_openvino/tr_openvino_detect" ]];then
  echo "Missing OpenVINO C++ binary; run scripts/build.sh tr on Intel TR PC" >&2;exit 1
fi
# TR does not start automatic driving. Camera hardware driver is configured separately.
USB_DEVICE="${NVWA_TR_USB_DEVICE:-}"
if [[ -n "$USB_DEVICE" ]];then
  [[ -e "$USB_DEVICE" ]] || { echo "TR camera device missing: $USB_DEVICE" >&2;exit 1; }
  exec ros2 launch nvwa_tr_openvino tr_with_camera.launch.xml \
    model_xml:="$MODEL" inference_device:="$DEVICE" \
    device:="$USB_DEVICE" image_topic:="$IMAGE_TOPIC" class_count:="$CLASSES"
fi
exec ros2 launch nvwa_tr_openvino tr_openvino.launch.xml \
  model_xml:="$MODEL" device:="$DEVICE" image_topic:="$IMAGE_TOPIC" class_count:="$CLASSES"
