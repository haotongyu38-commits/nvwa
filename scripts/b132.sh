#!/usr/bin/env bash
# B132: 独立 seg 模型与当前 RGB-D 多塔恢复，保留 B131 主线隔离。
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
export B132_TOP_ROI="${B132_TOP_ROI:-1}"
export B132_STATIC_PAIR_DEPTH="${B132_STATIC_PAIR_DEPTH:-1}"
export B132_MOVING_PAIR_DEPTH="${B132_MOVING_PAIR_DEPTH:-1}"
export B132_LAYER_YAW="${B132_LAYER_YAW:-1}"
export B132_DISCOVERY="${B132_DISCOVERY:-1}"
export B132_TIGHT_NATIVE_ROI="${B132_TIGHT_NATIVE_ROI:-1}"
export B132_OCCLUDED_TOWER_RECOVERY="${B132_OCCLUDED_TOWER_RECOVERY:-1}"
export B132_WEAK_DEPTH_RECOVERY="${B132_WEAK_DEPTH_RECOVERY:-1}"
export B132_VISIBLE_FACE_MATCH="${B132_VISIBLE_FACE_MATCH:-1}"
export B132_PAIR_RGB_CONSENSUS="${B132_PAIR_RGB_CONSENSUS:-1}"
export B132_POSE_PARTNER="${B132_POSE_PARTNER:-1}"
export B132_OBSERVED_TOWERS="${B132_OBSERVED_TOWERS:-1}"
export B131_LOW_CONF_PROPOSALS="${B131_LOW_CONF_PROPOSALS:-1}"

# TensorRT 运行时库（trtexec / C++ 节点都要）
TRT_ROOT="${TRT_ROOT:-/usr/local/TensorRT-10.13.2.6}"
if [[ -d "$TRT_ROOT/lib" ]]; then
  export TENSORRT_ROOT="$TRT_ROOT"
  case ":${LD_LIBRARY_PATH:-}:" in *":$TRT_ROOT/lib:"*) ;; *) export LD_LIBRARY_PATH="$TRT_ROOT/lib:${LD_LIBRARY_PATH:-}" ;; esac
fi

# ---- 引擎摘要校验：同名文件被换掉必须被发现 ----
# b123.sh 只钉了 ROI 引擎（~/.config/nvwa/b123_roi.sha256），B132 把三个引擎都钉住。
export B132_MODEL_DIR="$(realpath -m -- "${B132_MODEL_DIR:-$root/models/b56/r9}")"
verify_engines() {
  python3 "$root/scripts/b132_bundle.py" "$B132_MODEL_DIR"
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
    "$py" "$root/scripts/b132_bundle.py" --inspect "$B132_MODEL_DIR"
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
    for t in b132_observed_tower b132_card_stability b132_top_roi track_reference preview_tower_semantics weighted_preview_fusion b131_far_instance b131_seg_proposal b130_stack b130_seam_core b130_display_policy; do
      g++ -std=c++17 -O2 -pthread -Invwa_common/include "nvwa_common/test/test_$t.cpp" -o "$tmp/check"
      "$tmp/check"
    done
    # Drives the far-mask face verifier and the derived top-from-base geometry,
    # so it needs Eigen and OpenCV like the replay tools do.
    read -r -a cvflags <<< "$(pkg-config --cflags --libs opencv4)"
    for t in b131_pair_geometry b131_measured_stack b130_seam_adapter; do
      g++ -std=c++17 -O2 -pthread -I/usr/include/eigen3 -Invwa_common/include \
        "nvwa_common/test/test_$t.cpp" "${cvflags[@]}" -o "$tmp/check"
      "$tmp/check"
    done
    g++ -std=c++17 -O2 -pthread -I/usr/include/eigen3 -Invwa_common/include \
      nvwa_common/test/test_b132_top_from_base.cpp "${cvflags[@]}" -o "$tmp/check"
    "$tmp/check"
    # Multi-frame cloud support: its own track rules and its own end-to-end
    # refusal/acceptance, on the same unchanged far-mask gates.
    g++ -std=c++17 -O2 -pthread -I/usr/include/eigen3 -Invwa_common/include \
      nvwa_common/test/test_b132_far_cloud_fusion.cpp "${cvflags[@]}" -o "$tmp/check"
    "$tmp/check"
    # Which face of a verified base cube is its TOP face. The far 0.35 base is a
    # FRONT-face fit, so axes.col(2) there is its depth axis and the vertical
    # axis has to be chosen by gravity alignment (baseTopPlane), not assumed.
    g++ -std=c++17 -O2 -pthread -I/usr/include/eigen3 -Invwa_common/include \
      nvwa_common/test/test_b132_far_base_axis.cpp "${cvflags[@]}" -o "$tmp/check"
    "$tmp/check"
    # The visibility-aware comparison of the 0.20 layer with the part of the
    # token's shell the camera can actually see, and its refusal matrix.
    g++ -std=c++17 -O2 -pthread -I/usr/include/eigen3 -Invwa_common/include \
      nvwa_common/test/test_b132_top_from_base_visible.cpp "${cvflags[@]}" -o "$tmp/check"
    "$tmp/check"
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
  replay-contacts)
    [[ ( $# -eq 1 || ( $# -eq 2 && "$2" == --flow ) ) && -d "$1" ]] || {
      echo "用法: bash scripts/b132.sh replay-contacts 调试包解压后的frames目录 [--flow]" >&2; exit 2;
    }
    frames="$(realpath -- "$1")"
    mapfile -d '' -t captures < <(find "$frames" -mindepth 2 -maxdepth 2 -type f -path '*/frame_*/COMPLETE' -printf '%h\0' | sort -zV)
    (( ${#captures[@]} )) || { echo "没有完整的 frame_* 原始帧" >&2; exit 2; }
    mkdir -p build/b132_pair_replay
    bin=build/b132_pair_replay/contacts
    flags=()
    if [[ "${2:-}" == --flow ]]; then
      bin=build/b132_pair_replay/contacts_flow
      pkg-config --exists opencv4 || { echo "回放光流需要 OpenCV 4 开发库" >&2; exit 2; }
      read -r -a cvflags <<< "$(pkg-config --cflags --libs opencv4)"
      flags=(-DB132_REPLAY_FLOW -Invwa_br/nvwa_br_tensorrt/src "${cvflags[@]}")
    fi
    g++ -std=c++17 -O2 -Invwa_common/include nvwa_common/test/b132_contact_replay.cpp "${flags[@]}" -o "$bin"
    exec "$bin" "${captures[@]}"
    ;;
  replay-pairs)
    [[ ( $# -eq 1 || ( $# -eq 2 && "$2" == --raw-cad ) ) && -d "$1" ]] || {
      echo "用法: bash scripts/b132.sh replay-pairs 调试包解压后的frames目录 [--raw-cad]" >&2; exit 2;
    }
    replay_flags=()
    if [[ "${2:-}" == --raw-cad ]]; then replay_flags+=(--raw-cad); fi
    frames="$(realpath -- "$1")"
    mapfile -d '' -t captures < <(find "$frames" -mindepth 1 -maxdepth 1 -type d -name 'frame_*' -print0 | sort -zV)
    (( ${#captures[@]} )) || { echo "没有 frame_* 原始帧目录" >&2; exit 2; }
    read -r -a cvflags <<< "$(pkg-config --cflags --libs opencv4)"
    mkdir -p build/b132_pair_replay
    g++ -std=c++17 -O2 -I/usr/include/eigen3 -Invwa_common/include \
      nvwa_common/test/b132_pair_replay.cpp "${cvflags[@]}" -o build/b132_pair_replay/replay
    exec build/b132_pair_replay/replay "${replay_flags[@]}" "${captures[@]}"
    ;;
  # Offline far-mask replay: one FARMASK line per mask, session-ordered so the
  # multi-frame cloud history is fed exactly as the node feeds it.
  replay-farmask)
    [[ $# -ge 1 && -d "$1" ]] || {
      echo "用法: bash scripts/b132.sh replay-farmask 调试包解压后的frames目录" >&2; exit 2; }
    frames="$(realpath -- "$1")"
    mapfile -d '' -t captures < <(find "$frames" -mindepth 1 -maxdepth 1 -type d -name 'frame_*' -print0 | sort -zV)
    (( ${#captures[@]} )) || { echo "没有 frame_* 原始帧目录" >&2; exit 2; }
    read -r -a cvflags <<< "$(pkg-config --cflags --libs opencv4)"
    mkdir -p build/b132_pair_replay
    g++ -std=c++17 -O2 -I/usr/include/eigen3 -Invwa_common/include \
      nvwa_common/test/b132_far_mask_replay.cpp "${cvflags[@]}" -o build/b132_pair_replay/farmask
    exec build/b132_pair_replay/farmask "${captures[@]}"
    ;;
  # Offline tower-card display replay: the recorded per-frame card rows of one
  # session in `sequence` order through the real display hysteresis header.
  #   export: python3 scripts/b132_flicker_audit.py <debug dir> --cards cards.tsv
  replay-card)
    [[ $# -ge 1 && -f "$1" ]] || {
      echo "用法: bash scripts/b132.sh replay-card cards.tsv [--appear N --disappear M --max-hold-ms X]" >&2; exit 2; }
    cards="$(realpath -- "$1")"
    shift
    mkdir -p build/b132_pair_replay
    g++ -std=c++17 -O2 -I/usr/include/eigen3 -Invwa_common/include \
      nvwa_common/test/b132_card_replay.cpp -o build/b132_pair_replay/card
    exec build/b132_pair_replay/card "$cards" "$@"
    ;;
  replay) exec bash scripts/b128_replay.sh replay "$@" ;;
  *) echo "Usage: bash scripts/b132.sh engines|build|build-lowmem|test|check|baseline|shadow|run|debug [preview|shadow]|mark|audit DIR|replay-contacts FRAMES [--flow]|replay-pairs FRAMES|replay-farmask FRAMES|replay-card CARDS_TSV|replay ..."; exit 2 ;;
esac
