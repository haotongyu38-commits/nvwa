#!/usr/bin/env bash
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$HERE/common.sh"
[[ $# -eq 1 && -s "$1" ]] || { echo "Usage: $0 /absolute/path/best.pt" >&2;exit 2; }
command -v yolo >/dev/null || { echo "Install Ultralytics CLI in a TRAINING/EXPORT environment" >&2;exit 1; }
command -v nvidia-smi >/dev/null || { echo "BR NVIDIA GPU required" >&2;exit 1; }
INPUT="$(realpath "$1")"
mkdir -p "$NVWA_ROOT/models/br/tower_pose"
TARGET="$NVWA_ROOT/models/br/tower_pose/best.engine"
[[ ! -e "$TARGET" ]] || { echo "Engine already exists; back it up first: $TARGET" >&2;exit 1; }
# Ultralytics CLI export is the only Python-dependent step; production runtime is pure C++.
yolo export model="$INPUT" format=engine imgsz=960 half=True device=0 batch=1 dynamic=False nms=False
BUILT="${INPUT%.pt}.engine"
[[ -s "$BUILT" ]] || { echo "Ultralytics did not produce expected .engine: $BUILT" >&2;exit 1; }
cp -- "$BUILT" "$TARGET"
sha256sum "$TARGET" > "$TARGET.sha256"
echo "BR TensorRT FP16 export: $TARGET"
echo "IMPORTANT: actual engine I/O and dtype must pass the BR C++ runtime's strict validation."
