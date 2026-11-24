#!/usr/bin/env bash
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$HERE/common.sh"
[[ $# -eq 1 && -s "$1" ]] || { echo "Usage: $0 /absolute/path/tr_visual_detector.pt" >&2;exit 2; }
command -v yolo >/dev/null || { echo "Ultralytics CLI required only for export" >&2;exit 1; }
INPUT="$(realpath "$1")"
DEST="$NVWA_ROOT/models/tr/vision"
mkdir -p "$DEST"
[[ ! -e "$DEST/model.xml" && ! -e "$DEST/model.bin" ]] ||
  { echo "OpenVINO model already exists; back it up first" >&2;exit 1; }
# TR Intel CPU, raw detect output required by the C++ OpenVINO node.
yolo export model="$INPUT" format=openvino imgsz=640 device=cpu dynamic=False nms=False
RESULT="${INPUT%.pt}_openvino_model"
[[ -s "$RESULT/$(basename "${INPUT%.pt}").xml" ]] ||
  { echo "OpenVINO export directory XML not found; check $RESULT" >&2;exit 1; }
cp -- "$RESULT/$(basename "${INPUT%.pt}").xml" "$DEST/model.xml"
cp -- "$RESULT/$(basename "${INPUT%.pt}").bin" "$DEST/model.bin"
sha256sum "$DEST/model.xml" "$DEST/model.bin" > "$DEST/model.sha256"
echo "TR Intel OpenVINO IR: $DEST/model.xml"
echo "Verify task=detect, output [1,4+nc,N] and class_count before running."
