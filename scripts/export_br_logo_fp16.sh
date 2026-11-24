#!/usr/bin/env bash
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$HERE/common.sh"
[[ $# -eq 1 && -s "$1" && "$1" == *.pt ]] || { echo "Usage: bash $0 /absolute/path/logo_best.pt" >&2;exit 2; }
command -v yolo >/dev/null || { echo "Ultralytics CLI required in export environment" >&2;exit 1; }
command -v nvidia-smi >/dev/null || { echo "NVIDIA GPU required" >&2;exit 1; }
INPUT="$(realpath "$1")"
TARGET="$NVWA_ROOT/models/br/meic_logo/best.engine"
[[ ! -e "$TARGET" ]] || { echo "Refusing to overwrite $TARGET" >&2;exit 1; }
TMP="$(mktemp -d)"
trap 'rm -rf -- "$TMP"' EXIT
cp -- "$INPUT" "$TMP/logo.pt"
yolo export model="$TMP/logo.pt" format=engine imgsz=640 half=True device=0 batch=1 dynamic=False nms=False
[[ -s "$TMP/logo.engine" ]] || { echo "Engine export failed" >&2;exit 1; }
mkdir -p "$(dirname "$TARGET")"
cp -- "$TMP/logo.engine" "$TARGET"
sha256sum "$TARGET" > "$TARGET.sha256"
echo "Logo engine: $TARGET (requires one-class raw 5-channel output and float32 I/O)"
