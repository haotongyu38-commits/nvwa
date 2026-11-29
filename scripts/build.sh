#!/usr/bin/env bash
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$HERE/common.sh"
ROLE="${1:-cpu}"
[[ -f /opt/ros/humble/setup.bash ]] || { echo "ROS2 Humble not found" >&2;exit 1; }
set +u;source /opt/ros/humble/setup.bash;set -u
cd "$NVWA_ROOT"
case "$ROLE" in
  br)
    echo "Building BR with TensorRT 10 support (NVIDIA machine only)"
    colcon build --symlink-install --cmake-args -DNVWA_BUILD_TENSORRT=ON
    for model in pose seg led logo mustika; do
      [[ -x "install/nvwa_br_tensorrt/lib/nvwa_br_tensorrt/br_tensorrt_${model}" ]] ||
        { echo "Required BR TensorRT executable missing: br_tensorrt_${model}" >&2; exit 1; }
    done
    ;;
  tr)
    echo "Building TR with OpenVINO on Intel machine (OpenVINO Runtime required)"
    colcon build --symlink-install --packages-up-to nvwa_tr_openvino nvwa_usb_camera
    [[ -x install/nvwa_tr_openvino/lib/nvwa_tr_openvino/tr_openvino_detect ]] ||
      { echo "TR OpenVINO executable missing; check OpenVINO CMake installation" >&2;exit 1; }
    ;;
  cpu|ci)
    echo "CPU/CI build: no BR YOLO inference backend; not a BR production deployment"
    colcon build --symlink-install --cmake-args -DNVWA_BUILD_TENSORRT=OFF
    ;;
  *) echo "Usage: $0 [br|tr|cpu]" >&2; exit 2;;
esac
echo "Build completed: $ROLE"
