#!/usr/bin/env bash
set -Eeuo pipefail
cd "$(dirname "$0")/.."
export B54_LIVE=1 B53_SHOW_DEBUG=1 B53_ENABLE_DEPTH=1 B53_VIEW=rendered
export B53_PREVIEW_TRANSPORT=shm B53_TRANSPORT=ipc
export B53_CONSOLE_STATS="${B53_CONSOLE_STATS:-0}"
export OPENBLAS_NUM_THREADS="${B54_BLAS_THREADS:-1}" OMP_NUM_THREADS=1
export B53_DEBUG_LANG="${B53_DEBUG_LANG:-zh}"
export B53_ASSUME_LEVEL="${B53_ASSUME_LEVEL:-1}" B53_ASSUME_SPLIT_MODEL="${B53_ASSUME_SPLIT_MODEL:-1}"
export B53_TARGET_UP="${B53_TARGET_UP:-RED_UP}"
case "${B54_MODE:-dual}" in
dual)
  export B53_MODE=box
  if [[ -z "${B53_INSTALL_SETUP:-}" && ! -r install/setup.bash ]]; then
    export B53_INSTALL_SETUP=/data/workspace/nvwa_b53/install/setup.bash
  fi
  if [[ -n "${B53_INSTALL_SETUP:-}" && ! -r "$B53_INSTALL_SETUP" ]]; then
    echo "[B54] Missing compiled workspace: $B53_INSTALL_SETUP" >&2
    echo "[B54] Set B53_INSTALL_SETUP or use B54_MODE=geometry" >&2; exit 1
  fi
  ;;
geometry) export B53_MODE=camera
  # A locally installed RealSense wrapper may be in the B53 overlay.
  if [[ -z "${B53_INSTALL_SETUP:-}" && ! -r install/setup.bash && -r /data/workspace/nvwa_b53/install/setup.bash ]]; then
    export B53_INSTALL_SETUP=/data/workspace/nvwa_b53/install/setup.bash
  fi
  ;;
*) echo "B54_MODE must be dual or geometry" >&2; exit 2 ;;
esac
exec bash scripts/b53_camera.sh
