#!/usr/bin/env bash
set -Eeuo pipefail
ROLE="${1:-br}"
[[ "$ROLE" == br || "$ROLE" == tr ]] || { echo "Usage: $0 br|tr" >&2;exit 2; }
echo "=== $ROLE hardware ==="
uname -a
ls -l /dev/serial/by-id/* 2>/dev/null || true
ls -l /dev/v4l/by-id/* 2>/dev/null || true
if [[ "$ROLE" == br ]];then
  if command -v nvidia-smi >/dev/null;then nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv,noheader;else echo "NVIDIA driver not detected";fi
  ldconfig -p 2>/dev/null | grep -E 'libnvinfer.so|libcudart.so' | head -5 || true
else
  if command -v benchmark_app >/dev/null;then benchmark_app -h >/dev/null 2>&1 && echo "OpenVINO benchmark_app present";fi
  echo "TR must run without CUDA/TensorRT and without BR DDS connections."
fi
if command -v ros2 >/dev/null;then ros2 --help >/dev/null && echo "ROS2 CLI present";fi
