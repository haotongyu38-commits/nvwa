#!/usr/bin/env bash
# Existing C++ perception and UI, opt-in bounded native raw capture.
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
stamp="$(date +%Y%m%d_%H%M%S)_$$"
out="$HOME/nvwa_b130_capture_$stamp"
label=B130
if [[ "${B131_CAPTURE:-}" == events ]]; then
  label=B131
  out="${B132_DEBUG_PREFIX:-$HOME/nvwa_b132_debug_}$stamp"
fi
mkdir -p "$out/frames"
export B130_CAPTURE_DIR="$out/frames"
export B130_STACK=1 B130_MATERIAL=1
export PYTHONNOUSERSITE=1
# Config b56_r9.yaml already enables the existing trace recorder.
{
  git rev-parse HEAD
  git branch --show-current
  git status --short --untracked-files=no
  printf 'B130_STACK=%s\nB130_MATERIAL=%s\n' "$B130_STACK" "$B130_MATERIAL"
  if [[ "$label" == B131 ]]; then
    env | LC_ALL=C grep -E '^B(123|128|129|130|131|132)_[A-Z0-9_]+=' | sort || true
    nvidia-smi --query-gpu=name,driver_version --format=csv 2>/dev/null || true
    df -h "$out"
  fi
  uname -a
} > "$out/session.txt"
cp configs/bringup/b56_r9.yaml "$out/config.yaml"
sha256sum "${B132_MODEL_DIR:-models/b56/r9}"/r9_{box_detect_cls,box_instance_seg,cube_kpt8_roi}_fp16.engine > "$out/engines.sha256" 2>/dev/null || true
finish(){
  local rc=$?
  trap - EXIT INT TERM
  local count
  count="$(find "$out/frames" -name COMPLETE -type f | wc -l)"
  printf 'launcher_exit=%s\ncomplete_frames=%s\n' "$rc" "$count" >> "$out/session.txt"
  if [[ "$count" -eq 0 ]]; then
    echo "[$label] WARNING: no complete raw RGB-D frames; inspect startup and trace."
  fi
  local archive="$out.tar.gz"
  if [[ "$label" == B131 ]]; then
    rm -f "$out/active.pid"
    echo "[B131] 正在按采集时间和帧号整理日志，请等待打包完成。"
    if ! python3 scripts/b131_audit.py "$out" --out "$out/report" > "$out/analysis.log" 2>&1; then
      echo "[B131] 日志缺失或不完整，保留所有原始文件。请检查 analysis.log 和 console.log。" >&2
    fi
  fi
  if tar -czf "$archive.tmp" -C "$HOME" "$(basename "$out")"; then
    mv "$archive.tmp" "$archive"
    echo "[$label] Complete frames: $count"
    echo "[$label] Upload: $archive"
  else
    echo "[$label] Packaging failed; original data preserved in $out" >&2
    rm -f "$archive.tmp"
    [[ "$rc" -ne 0 ]] || rc=1
  fi
  exit "$rc"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
if [[ "$label" == B131 ]]; then
  echo "$$" > "$out/active.pid"
  mkdir -p "$out/frames/trace"
  echo "[B131] 窗口内按 M 标记问题，Q 退出，或在此按一次 Ctrl+C。退出后请等待打包。"
  echo "[B131] 日志写入 $out/console.log"
  # No tee or tail. Keep the entire launcher transcript, including failures.
  bash scripts/b123.sh run three > "$out/console.log" 2>&1 || {
    rc=$?
    if [[ "$rc" -ne 130 && "$rc" -ne 143 ]]; then
      echo "[B131] 视觉进程已结束，退出码 $rc。详见包内 console.log。"
    fi
    exit "$rc"
  }
else
  echo "[B130] Keep the normal debug window open; capture near, far and offset stacks, then Ctrl+C."
  echo "[B130] Native raw capture: at most 48 complete frames, spaced at least 1.5s apart."
  bash scripts/b123.sh run three 2>&1 | tee "$out/console.log"
fi
