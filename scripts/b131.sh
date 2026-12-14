#!/usr/bin/env bash
# BR R9 only. Keep the existing build receipt, engine and overlay checks.
set -eo pipefail
cd "$(dirname "$0")/.."
cmd="${1:-help}"
if (( $# )); then shift; fi
export B128_METRIC_RECT="${B128_METRIC_RECT:-off}" B128_ZOOM=off
export B130_STACK=1 B130_MATERIAL=1 B131_SEG_ROI="${B131_SEG_ROI:-1}"
# Independent color/depth component scanning is opt-in, not a detector.
export B131_SCAN="${B131_SCAN:-0}"
case "$cmd" in
  build|test) exec bash scripts/b123.sh "$cmd" ;;
  build-lowmem)
    # Limit both package scheduling and native compilation. In particular,
    # the standalone and component targets compile the same large C++ source.
    export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1
    echo "[B131] Low-memory build: sequential packages, one compile job, existing build cache."
    exec bash scripts/b123.sh build --low-memory ;;
  check)
    tmp="$(mktemp -d)"
    trap 'rm -f "$tmp/check"; rmdir "$tmp"' EXIT
    for t in preview_tower_semantics preview_class_stability preview_display_kalman weighted_preview_fusion b131_far_instance b131_seg_proposal b130_stack b130_seam_core b130_display_policy; do
      g++ -std=c++17 -O2 -pthread -Invwa_common/include "nvwa_common/test/test_$t.cpp" -o "$tmp/check"
      "$tmp/check"
    done
    python3 scripts/b54_debug_capture.py --self-test
    python3 -B scripts/test_b131_audit.py
    ;;
  baseline|shadow|run)
    # Show the real YOLO Pose/Seg candidates in the upper pane by default.
    # Set B56_RAW_CANDIDATES=0 explicitly to inspect verified geometry instead.
    export B56_RAW_CANDIDATES="${B56_RAW_CANDIDATES:-1}"
    case "$cmd" in
      baseline) export B131_MODE=off ;;
      shadow) export B131_MODE=shadow ;;
      run) export B131_MODE=preview ;;
    esac
    unset B130_CAPTURE_DIR B131_CAPTURE
    exec bash scripts/b123.sh run three ;;
  debug|capture)
    export B56_RAW_CANDIDATES="${B56_RAW_CANDIDATES:-1}"
    export B131_MODE="${1:-preview}" B131_CAPTURE=events
    case "$B131_MODE" in
      preview) export B131_SHOW_UNVERIFIED="${B131_SHOW_UNVERIFIED:-0}" ;;
      shadow) ;;
      *) echo "Use debug [preview|shadow]" >&2; exit 2 ;;
    esac
    exec bash scripts/b130_capture.sh ;;
  mark)
    shopt -s nullglob
    dirs=()
    for f in "$HOME"/nvwa_b131_debug_*/active.pid; do
      read -r pid < "$f" || continue
      if [[ "$pid" =~ ^[0-9]+$ ]] && kill -0 "$pid" 2>/dev/null; then dirs+=("${f%/*}"); fi
    done
    [[ ${#dirs[@]} == 1 ]] || { echo "Expected one active debug session. Found ${#dirs[@]}." >&2; exit 2; }
    touch "${dirs[0]}/frames/TRIGGER"
    echo "Manual capture requested in ${dirs[0]}" ;;
  audit) exec python3 scripts/b131_audit.py "$@" ;;
  replay) exec bash scripts/b128_replay.sh replay "$@" ;;
  *) echo "Usage: bash scripts/b131.sh build|build-lowmem|test|check|baseline|shadow|run|debug [preview|shadow]|mark|audit DIR [--out DIR]|replay ..."; exit 2 ;;
esac
