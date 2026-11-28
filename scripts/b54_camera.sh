#!/usr/bin/env bash
set -Eeuo pipefail
cd "$(dirname "$0")/.."
# B54 runtime is native C++; never fall back to an old Python viewer.
[[ -r install/setup.bash ]] || { echo "[B54] Build the native B54 workspace first." >&2; exit 1; }
export B53_INSTALL_SETUP="$PWD/install/setup.bash"
export B54_LIVE=1 B53_SHOW_DEBUG=1 B53_ENABLE_DEPTH=1 B53_VIEW=rendered
export B53_PREVIEW_TRANSPORT=shm
export B53_TRANSPORT="${B53_TRANSPORT:-ipc}"
export B53_CONSOLE_STATS="${B53_CONSOLE_STATS:-0}"
export B53_ASSUME_LEVEL="${B53_ASSUME_LEVEL:-1}" B53_ASSUME_SPLIT_MODEL="${B53_ASSUME_SPLIT_MODEL:-1}"
export B53_TARGET_UP="${B53_TARGET_UP:-RED_UP}"
case "${B54_MODE:-dual}" in
dual) export B53_MODE=box B54_OLD_GEOMETRY=1 B54_EXPERIMENTAL=0 ;;
compare) export B53_MODE=box B54_OLD_GEOMETRY=1 B54_EXPERIMENTAL=1 ;;
geometry) export B53_MODE=camera B54_OLD_GEOMETRY=0 B54_EXPERIMENTAL=1 ;;
*) echo "B54_MODE must be dual, compare or geometry" >&2; exit 2 ;;
esac
exec bash scripts/b53_camera.sh
