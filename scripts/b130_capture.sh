#!/usr/bin/env bash
# Existing C++ perception and UI, opt-in bounded native raw capture.
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
stamp="$(date +%Y%m%d_%H%M%S)_$$"
out="$HOME/nvwa_b130_capture_$stamp"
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
  uname -a
} > "$out/session.txt"
cp configs/bringup/b56_r9.yaml "$out/config.yaml"
sha256sum models/b56/r9/*.engine > "$out/engines.sha256" 2>/dev/null || true
finish(){
  local rc=$?
  trap - EXIT INT TERM
  local count
  count="$(find "$out/frames" -name COMPLETE -type f | wc -l)"
  printf 'launcher_exit=%s\ncomplete_frames=%s\n' "$rc" "$count" >> "$out/session.txt"
  if [[ "$count" -eq 0 ]]; then
    echo "[B130] WARNING: no complete raw RGB-D frames; inspect startup and trace."
  fi
  local archive="$out.tar.gz"
  if tar -czf "$archive.tmp" -C "$HOME" "$(basename "$out")"; then
    mv "$archive.tmp" "$archive"
    echo "[B130] Complete frames: $count"
    echo "[B130] Upload: $archive"
  else
    echo "[B130] Packaging failed; original data preserved in $out" >&2
    rm -f "$archive.tmp"
    [[ "$rc" -ne 0 ]] || rc=1
  fi
  exit "$rc"
}
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
echo "[B130] Keep the normal debug window open; capture near, far and offset stacks, then Ctrl+C."
echo "[B130] Native raw capture: at most 48 complete frames, spaced at least 1.5s apart."
bash scripts/b123.sh run three 2>&1 | tee "$out/console.log"
