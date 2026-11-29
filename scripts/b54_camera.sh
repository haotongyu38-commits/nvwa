#!/usr/bin/env bash
set -Eeuo pipefail
cd "$(dirname "$0")/.."
[[ -r install/setup.bash ]] || { echo "[B54] Build the native B54 workspace first." >&2; exit 1; }
# Default B54 camera command is the joint desktop test. The private box-only
# child is also available explicitly for camera-only diagnostics.
if [[ "${1:-}" == --box-only ]]; then
  shift
else
  exec bash scripts/b54_optical_demo.sh br "${1:-configs/bringup/b54_camera.yaml}"
fi
# Read once at startup. No Python perception/GUI process is started.
config="$(realpath -- "${1:-configs/bringup/b54_camera.yaml}")"
export B54_CAMERA_CONFIG="$config"
values="$(python3 scripts/b54_bringup_config.py "$config")" || exit 2
while IFS= read -r assignment; do
  [[ -n "$assignment" ]] && export "$assignment"
done <<< "$values"
if [[ "${B54_HEADLESS:-0}" == 1 ]]; then export B53_SHOW_DEBUG=0; fi
export B53_INSTALL_SETUP="$PWD/install/setup.bash"
export B54_LIVE=1 B53_ENABLE_DEPTH=1 B53_VIEW=rendered B53_PREVIEW_TRANSPORT=shm
case "$B54_MODE" in
dual) export B53_MODE=box B54_OLD_GEOMETRY=1 B54_EXPERIMENTAL=0 ;;
compare) export B53_MODE=box B54_OLD_GEOMETRY=1 B54_EXPERIMENTAL=1 ;;
geometry) export B53_MODE=camera B54_OLD_GEOMETRY=0 B54_EXPERIMENTAL=1 ;;
esac
echo "[B54] Config: $config | target=$B53_TARGET_UP | tower=$B53_TARGET_TOWER | mode=$B54_MODE"
exec bash scripts/b53_camera.sh
