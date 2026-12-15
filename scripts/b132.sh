#!/usr/bin/env bash
# B132: B131 的独立分支，唯一差别是实例分割模型换成 tower_v3 训练的 yolo11s-seg。
# 与 nvwa_b131 完全隔离：自己的 worktree、自己的 build/install、自己的 debug 目录前缀、
# 自己的 ROS domain、自己的引擎摘要清单。
#
#   bash scripts/b132.sh engines      # 校验三个引擎的摘要与契约（不做别的）
#   bash scripts/b132.sh build        # 编译（首次较慢）
#   bash scripts/b132.sh check        # 编译并跑单元测试（不依赖 GPU/相机）
#   bash scripts/b132.sh run          # 起车（preview 模式）
#   bash scripts/b132.sh debug [preview|shadow]
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
cmd="${1:-help}"
if (( $# )); then shift; fi

# ---- 与 131 隔离的运行期差异 ----
export NVWA_TREE_ROOT="$root"
export B132_DEBUG_PREFIX="${B132_DEBUG_PREFIX:-$HOME/nvwa_b132_debug_}"
export B128_METRIC_RECT="${B128_METRIC_RECT:-off}" B128_ZOOM=off
export B130_STACK=1 B130_MATERIAL=1 B131_SEG_ROI="${B131_SEG_ROI:-1}"
export B131_LOW_CONF_PROPOSALS="${B131_LOW_CONF_PROPOSALS:-1}"

# TensorRT 运行时库（trtexec / C++ 节点都要）
TRT_ROOT="${TRT_ROOT:-/usr/local/TensorRT-10.13.2.6}"
if [[ -d "$TRT_ROOT/lib" ]]; then
  export TENSORRT_ROOT="$TRT_ROOT"
  case ":${LD_LIBRARY_PATH:-}:" in *":$TRT_ROOT/lib:"*) ;; *) export LD_LIBRARY_PATH="$TRT_ROOT/lib:${LD_LIBRARY_PATH:-}" ;; esac
fi

# ---- 引擎摘要校验：同名文件被换掉必须被发现 ----
# b123.sh 只钉了 ROI 引擎（~/.config/nvwa/b123_roi.sha256），B132 把三个引擎都钉住。
verify_engines() {
  local dir="$root/models/b56/r9" sums="$root/models/b56/r9/SHA256SUMS"
  [[ -r "$sums" ]] || { echo "[B132] 缺少引擎清单 $sums" >&2; return 1; }
  local rc=0
  while read -r want file; do
    [[ -z "$want" || "$want" == \#* ]] && continue
    local path="$dir/${file#\*}"
    [[ -f "$path" ]] || { echo "[B132] 缺少引擎 ${file#\*}" >&2; rc=1; continue; }
    local got
    got="$(sha256sum "$path" | cut -d' ' -f1)"
    if [[ "$got" != "$want" ]]; then
      echo "[B132] 引擎摘要不一致: ${file#\*}" >&2
      echo "        清单 $want" >&2
      echo "        实际 $got" >&2
      rc=1
    fi
  done < "$sums"
  (( rc == 0 )) && echo "[B132] 三个引擎摘要校验通过"
  return $rc
}

case "$cmd" in
  engines)
    verify_engines
    # 引擎反序列化检查需要 tensorrt python 模块：本机只有 conda yolo12 环境有
    py="${B132_PY:-}"
    if [[ -z "$py" ]]; then
      for c in "$HOME/miniconda3/envs/yolo12/bin/python" python3; do
        if command -v "$c" >/dev/null 2>&1 && "$c" -c "import tensorrt" >/dev/null 2>&1; then py="$c"; break; fi
      done
    fi
    [[ -n "$py" ]] || { echo "[B132] 找不到带 tensorrt 的 python（可设 B132_PY=...）" >&2; exit 2; }
    "$py" "$root/scripts/b132_seg_export.py" \
      --inspect "$root/models/b56/r9/r9_box_instance_seg_fp16.engine"
    ;;
  build)
    verify_engines
    # 本机 15 GB 内存：RelWithDebInfo 带 -g 时单个编译单元 RSS 实测 5.3~5.7 GB，
    # make 默认 -j$(nproc)=16 会直接被 OOM killer 杀掉 cc1plus。默认改成
    # Release（无 -g，单单元 ~1.1 GB）+ 4 路并行，可用环境变量覆盖。
    export B132_BUILD_TYPE="${B132_BUILD_TYPE:-Release}"
    case "$B132_BUILD_TYPE" in
      *Debug*) default_jobs=2 ;;   # 带调试符号：只允许 2 路
      *)       default_jobs=4 ;;
    esac
    jobs="${B132_JOBS:-$default_jobs}"
    avail_mb=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo)
    need_mb=$(( jobs * ($( [[ "$B132_BUILD_TYPE" == *Debug* ]] && echo 6000 || echo 1500) ) ))
    if (( avail_mb < need_mb )); then
      echo "[B132] 可用内存 ${avail_mb}MB 不足 ${need_mb}MB，把并行度降到 1" >&2
      jobs=1
    fi
    export MAKEFLAGS="-j${jobs}" CMAKE_BUILD_PARALLEL_LEVEL="${jobs}"
    echo "[B132] build type=${B132_BUILD_TYPE} 并行=${jobs} 可用内存=${avail_mb}MB"
    exec bash scripts/b123.sh build --low-memory ;;
  build-lowmem)
    verify_engines
    export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1
    echo "[B132] Low-memory build: sequential packages, one compile job."
    exec bash scripts/b123.sh build --low-memory ;;
  check)
    tmp="$(mktemp -d)"
    trap 'rm -f "$tmp/check"; rmdir "$tmp"' EXIT
    for t in preview_tower_semantics weighted_preview_fusion b131_far_instance b131_seg_proposal b130_stack b130_seam_core b130_display_policy; do
      g++ -std=c++17 -O2 -pthread -Invwa_common/include "nvwa_common/test/test_$t.cpp" -o "$tmp/check"
      "$tmp/check"
    done
    python3 scripts/b54_debug_capture.py --self-test
    python3 -B scripts/test_b131_audit.py
    ;;
  baseline|shadow|run)
    verify_engines
    # 编译记录与 HEAD 不一致时，b123.sh 会直接拒绝并给出难懂的提示；这里讲清楚。
    receipt="build/nvwa_br_tensorrt/b123_build_receipt"
    if [[ ! -r "$receipt" || "$(head -n 1 "$receipt")" != "$(git rev-parse HEAD)" ]]; then
      echo "[B132] 当前 HEAD $(git rev-parse --short HEAD) 与上次编译记录" \
           "$([[ -r "$receipt" ]] && head -c 7 "$receipt" || echo '（无记录）') 不一致。" >&2
      echo "       先编译（约 3 分钟，Release + 自适应并行）：" >&2
      echo "         bash scripts/b132.sh build" >&2
      echo "       或设 B132_AUTOBUILD=1 让本命令自动先编译。" >&2
      if [[ "${B132_AUTOBUILD:-0}" != "1" ]]; then exit 2; fi
      bash scripts/b132.sh build || exit 2
    fi
    case "$cmd" in
      baseline) export B131_MODE=off ;;
      shadow) export B131_MODE=shadow ;;
      run) export B131_MODE=preview ;;
    esac
    unset B130_CAPTURE_DIR B131_CAPTURE
    exec bash scripts/b123.sh run three ;;
  debug|capture)
    verify_engines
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
    for f in "$HOME"/nvwa_b132_debug_*/active.pid; do
      read -r pid < "$f" || continue
      if [[ "$pid" =~ ^[0-9]+$ ]] && kill -0 "$pid" 2>/dev/null; then dirs+=("${f%/*}"); fi
    done
    [[ ${#dirs[@]} == 1 ]] || { echo "Expected one active debug session. Found ${#dirs[@]}." >&2; exit 2; }
    touch "${dirs[0]}/frames/TRIGGER"
    echo "Manual capture requested in ${dirs[0]}" ;;
  audit) exec python3 scripts/b131_audit.py "$@" ;;
  replay) exec bash scripts/b128_replay.sh replay "$@" ;;
  *) echo "Usage: bash scripts/b132.sh engines|build|build-lowmem|test|check|baseline|shadow|run|debug [preview|shadow]|mark|audit DIR|replay ..."; exit 2 ;;
esac
