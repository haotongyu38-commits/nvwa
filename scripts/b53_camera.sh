#!/usr/bin/env bash
set -Eeuo pipefail
cd "$(dirname "$0")/.."

# ROS 2 setup scripts may reference unset trace variables; source safely under nounset.
set +u
source /opt/ros/humble/setup.bash
if [[ -n "${B53_INSTALL_SETUP:-}" ]]; then
  source "$B53_INSTALL_SETUP"
elif [[ -r install/setup.bash ]]; then
  source install/setup.bash
elif [[ "${B54_LIVE:-0}" != 1 || "${B53_MODE:-box}" != camera ]]; then
  echo "Missing install/setup.bash" >&2; exit 1
fi
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-21}"

base=/data/workspace/nvwa_update/r9/runs
pose="${POSE_ENGINE:-$base/r9_pose_v1_5_ft/weights/best.engine}"
seg="${SEG_ENGINE:-$base/r9_seg_v1_5_ft/weights/best.engine}"
export B53_MODE="${B53_MODE:-box}"
export B53_VIEW="${B53_VIEW:-rendered}"
# UI and periodic console telemetry are independent. Keep errors visible.
export B53_SHOW_DEBUG="${B53_SHOW_DEBUG:-1}"
export B53_CONSOLE_STATS="${B53_CONSOLE_STATS:-0}"
for option in "$B53_SHOW_DEBUG" "$B53_CONSOLE_STATS"; do
  [[ "$option" == 0 || "$option" == 1 ]] || { echo "B53_SHOW_DEBUG and B53_CONSOLE_STATS must be 0 or 1" >&2; exit 2; }
done
export B53_PREVIEW_TRANSPORT="${B53_PREVIEW_TRANSPORT:-shm}"
[[ "$B53_PREVIEW_TRANSPORT" == shm || "$B53_PREVIEW_TRANSPORT" == dds ]] || { echo "B53_PREVIEW_TRANSPORT must be shm or dds"; exit 2; }
[[ "$B53_VIEW" == rendered || "$B53_VIEW" == legacy ]] || { echo "B53_VIEW must be rendered or legacy"; exit 2; }
render_preview=0
old_geometry=1
if [[ "${B54_LIVE:-0}" == 1 ]]; then old_geometry="${B54_OLD_GEOMETRY:-1}"; fi
[[ "$old_geometry" == 0 || "$old_geometry" == 1 ]] || exit 2
# Geometry is independently scheduled from paired inference, including headless.
if [[ "$B53_MODE" == box && "$B53_SHOW_DEBUG" == 1 && "$B53_VIEW" == rendered ]]; then
  render_preview=1
fi
export B53_TRANSPORT="${B53_TRANSPORT:-ipc}"
[[ "$B53_TRANSPORT" == ipc || "$B53_TRANSPORT" == dds ]] || { echo "B53_TRANSPORT must be ipc or dds"; exit 2; }
[[ "$B53_MODE" == box || "$B53_MODE" == camera ]] || { echo "B53_MODE must be box or camera"; exit 2; }
ros2 pkg prefix realsense2_camera >/dev/null
if [[ "$B53_MODE" == box ]]; then
  for f in "$pose" "$seg"; do
    test -r "$f" || { echo "[B53] Missing TensorRT engine: $f"; exit 1; }
  done
  prefix="$(ros2 pkg prefix nvwa_br_tensorrt)"
  test -x "$prefix/lib/nvwa_br_tensorrt/br_tensorrt_box_pipeline" || {
    echo "[B53] Paired pipeline executable missing. Rebuild BR first."; exit 1;
  }
fi
if [[ "${B54_LIVE:-0}" == 1 ]]; then
  prefix="$(ros2 pkg prefix nvwa_br_tensorrt)"
  test -x "$prefix/lib/nvwa_br_tensorrt/br_b54_live" || { echo "[B54] C++ viewer missing. Build B54 first." >&2; exit 1; }
  if [[ -n "${B123_REQUIRED_PREFIX:-}" ]]; then
    [[ "$(realpath "$prefix")" == "$B123_REQUIRED_PREFIX" ]] &&
      LC_ALL=C grep -aFq B123_TOWER_CARDS_V4 "$prefix/lib/nvwa_br_tensorrt/br_b54_live" || {
      echo "[B123] Refusing stale/wrong viewer after overlay setup: $prefix" >&2; exit 2;
    }
    echo "[B123] Viewer: $(realpath "$prefix/lib/nvwa_br_tensorrt/br_b54_live")"
  fi
  [[ "$B53_PREVIEW_TRANSPORT" == shm ]] || { echo "[B54] Native comparison requires SHM" >&2; exit 2; }
else
  python3 -c 'import cv2, numpy, rclpy; from nvwa_interfaces.msg import CuboidKeypoints'
fi

# Pose and Seg share one acquired frame and one CPU preprocessing result.
# The D455 depth stream is intentionally disabled during Box-only validation:
# no current Box model consumes depth. Set B53_ENABLE_DEPTH=1 when testing RGB-D.
camera_args=(
  camera_namespace:=br camera_name:=wrist
  enable_color:=true enable_infra:=false
  enable_sync:=false rgb_camera.color_profile:="${B53_COLOR_PROFILE:-1280x720x30}"
  enable_depth:=false align_depth.enable:=false
)
if [[ "${B53_ENABLE_DEPTH:-0}" == "1" ]]; then
  camera_args+=(
    enable_depth:=true enable_sync:=true align_depth.enable:=true
    depth_module.depth_profile:="${B53_DEPTH_PROFILE:-848x480x30}"
  )
fi

pids=()
preview_dir=""
preview_path=""
declare -A child_names=()
cleanup() {
  local exit_code=$?
  trap - EXIT INT TERM
  if [[ -n "${B54_DEBUG_SUPERVISOR:-}" ]]; then
    printf 'launcher_exit=%s first_child=%s child_status=%s\n' "$exit_code" "${name:-startup_or_signal}" "${rc:-unknown}" > "$B54_DEBUG_SUPERVISOR"
  fi
  if [[ -n "${debug_pid:-}" ]]; then kill -TERM "$debug_pid" 2>/dev/null || true; fi
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done
  sleep 1
  for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
  wait || true
  if [[ -n "$preview_dir" ]]; then rm -f -- "$preview_dir/frame"; rmdir -- "$preview_dir" || true; fi
}
start() {
  local name="$1"
  shift
  setsid "$@" &
  local pid=$!
  pids+=("$pid")
  child_names["$pid"]="$name"
  echo "[B53] Started $name (pid=$pid)"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if [[ "$render_preview" == 1 && "$B53_SHOW_DEBUG" == 1 && "$B53_PREVIEW_TRANSPORT" == shm ]]; then
  preview_dir="$(mktemp -d /dev/shm/nvwa-b53.XXXXXXXX)"
  preview_path="$preview_dir/frame"
  echo "[B53] Display transport: shared memory ($preview_path)"
fi

echo "[B53] Starting D455 color stream and paired TensorRT Pose+Seg pipeline"
echo "[B53] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "[B53] Pose engine: $pose"
echo "[B53] Seg engine:  $seg"
echo "[B53] Depth enabled: ${B53_ENABLE_DEPTH:-0}"
echo "[B53] Debug window: $B53_SHOW_DEBUG | Console telemetry: $B53_CONSOLE_STATS"

# Start diagnostics before hardware discovery. Empty/failed sessions are
# kept as latest_attempt/latest; only the recorder promotes last_valid.
if [[ "${B54_LIVE:-0}" == 1 && "${B54_JITTER_AUDIT:-0}" == 1 ]]; then
  debug_dir="${B130_CAPTURE_DIR:+$B130_CAPTURE_DIR/trace}"
  debug_dir="${debug_dir:-$PWD/debug/b54}"
  mkdir -p "$debug_dir"
  debug_file="$debug_dir/session_$(date +%Y%m%d_%H%M%S)_${BASHPID}.jsonl.gz"
  export B54_DEBUG_SUPERVISOR="$debug_file.supervisor"
  export B54_DEBUG_REVISION="$(git rev-parse HEAD 2>/dev/null || true)"
  if [[ -f "$debug_dir/latest.jsonl.gz" && ! -L "$debug_dir/latest.jsonl.gz" ]]; then
    mv -- "$debug_dir/latest.jsonl.gz" "$debug_dir/legacy_latest_$.jsonl.gz"
  fi
  ln -sfn "$(basename "$debug_file")" "$debug_dir/latest_attempt.jsonl.gz"
  ln -sfn "$(basename "$debug_file")" "$debug_dir/latest.jsonl.gz"
  setsid /usr/bin/python3 scripts/b54_debug_capture.py "$debug_file" >"$debug_dir/capture_status.log" 2>&1 &
  debug_pid=$!
  echo "[B54] Debug session: $debug_file"
fi
if [[ "$B53_MODE" == box && "$B53_TRANSPORT" == ipc ]]; then
  # Check component registration before starting the hardware.
  types="$(ros2 component types)"
  if [[ "$types" != *"realsense2_camera::RealSenseNodeFactory"* || "$types" != *"BoxPipeline"* ]]; then
    echo "[B53] Required component missing. Rebuild the TensorRT package or use B53_TRANSPORT=dds." >&2
    exit 1
  fi
  echo "[B53] Transport: intra-process, shared C++ container"
  camera_name=composed
  camera_command=(ros2 launch nvwa_br_tensorrt b53_composed.launch.py \
    pose_engine_path:="$pose" seg_engine_path:="$seg" \
    enable_depth:="${B53_ENABLE_DEPTH:-0}" enable_imu:="${B56_ENABLE_IMU:-0}" old_geometry:="$old_geometry" preprocess_threads:="${B53_PREPROCESS_THREADS:-4}" render_preview:="$render_preview" preview_shm_path:="$preview_path" \
    color_profile:="${B53_COLOR_PROFILE:-1280x720x30}" depth_profile:="${B53_DEPTH_PROFILE:-848x480x30}" \
    pose_confidence:="${B53_POSE_CONFIDENCE:-0.5}" seg_confidence:="${B53_SEG_CONFIDENCE:-0.5}" \
    max_frame_age_s:="${B53_MAX_FRAME_AGE:-0.25}" rgbd_sync_tolerance_ms:="${B53_SYNC_MS:-12.0}")
else
  echo "[B53] Transport: separate ROS processes"
  if [[ "${B56_ENABLE_IMU:-0}" == 1 ]]; then
    echo "B56 IMU gravity currently requires IPC composed launch; refusing silent optical fallback." >&2
    exit 2
  fi
  camera_name=camera
  camera_command=(ros2 launch realsense2_camera rs_launch.py "${camera_args[@]}")
fi
# A loaded component can still be waiting for the D455 or its first frame.
start "$camera_name" "${camera_command[@]}"
if [[ "${B131_MODE:-off}" == preview || "${B131_MODE:-off}" == shadow ]]; then
  probe=(/usr/bin/python3 -u scripts/b53_wait_camera.py)
  if [[ "${B53_ENABLE_DEPTH:-0}" == 1 ]]; then probe+=(--depth); fi
  if ! timeout 20s "${probe[@]}" --seconds 15; then
    p="${pids[0]}"
    echo "[B53] No camera frames. Restarting the owned launch with RealSense initial_reset."
    kill -INT -- "-$p" 2>/dev/null || true
    for ((i=0;i<50;i++)); do
      if ! kill -0 -- "-$p" 2>/dev/null; then break; fi
      sleep .1
    done
    if kill -0 -- "-$p" 2>/dev/null; then
      kill -TERM -- "-$p" 2>/dev/null || true
      for ((i=0;i<30;i++)); do
        if ! kill -0 -- "-$p" 2>/dev/null; then break; fi
        sleep .1
      done
    fi
    if kill -0 -- "-$p" 2>/dev/null; then
      echo "[B53] Camera launch did not release its process group. Startup stopped." >&2
      exit 1
    fi
    wait "$p" || true
    pids=()
    if [[ -n "$preview_path" ]]; then rm -f -- "$preview_path"; fi
    start "$camera_name" "${camera_command[@]}" initial_reset:=true
    if ! timeout 25s "${probe[@]}" --seconds 20; then
      echo "[B53] Camera startup failed after one RealSense recovery attempt." >&2
      exit 1
    fi
  fi
fi
# Keep automatic exposure, but request constant frame rate where supported.
# This service call is bounded and does not change system configuration.
if [[ "${B53_FIXED_CAMERA_FPS:-1}" == 1 ]]; then
  if timeout 12s ros2 param set /br/wrist rgb_camera.auto_exposure_priority false; then
    echo "[B53] Auto exposure priority disabled (fixed FPS requested)"
  else
    echo "[B53] Camera option unavailable or service timed out; continuing"
  fi
fi
if [[ "$B53_MODE" == box && "$B53_TRANSPORT" == dds ]]; then
preview_args=()
if [[ -n "$preview_path" ]]; then preview_args=(-p "preview_shm_path:=$preview_path"); fi
start inference ros2 run nvwa_br_tensorrt br_tensorrt_box_pipeline --ros-args \
  -p image_topic:=/br/wrist/color/image_raw \
  -p debug_image_topic:=/br/vision/debug/image \
  -p pose_engine_path:="$pose" \
  -p seg_engine_path:="$seg" \
  -p pose_confidence:="${B53_POSE_CONFIDENCE:-0.5}" \
  -p seg_confidence:="${B53_SEG_CONFIDENCE:-0.5}" \
  -p max_frame_age_s:="${B53_MAX_FRAME_AGE:-0.25}" \
  -p rgbd_sync_tolerance_ms:="${B53_SYNC_MS:-12.0}" \
  -p preprocess_threads:=${B53_PREPROCESS_THREADS:-4} \
  -p publish_debug_image:=false \
  -p depth_preview:=$([[ "${B53_ENABLE_DEPTH:-0}" == 1 && "$old_geometry" == 1 ]] && echo true || echo false) \
  -p render_preview:=$([[ "$render_preview" == 1 ]] && echo true || echo false) "${preview_args[@]}"
fi

# Fail explicitly if a component constructor failed and the container stayed alive.
if [[ "$B53_MODE" == box && "$B53_TRANSPORT" == ipc ]]; then
  ready=0
  for ((i=0;i<12;i++)); do
    components="$(timeout 3s ros2 component list /b53_container 2>/dev/null || true)"
    if [[ "$components" == *"/br/wrist"* && "$components" == *"/br_tensorrt_box_pipeline"* ]]; then
      ready=1
      break
    fi
    sleep 1
  done
  if [[ "$ready" != 1 ]]; then
    echo "[B53] Component load failed; inspect the container log. B53_TRANSPORT=dds is the comparison mode." >&2
    exit 1
  fi
fi
# One raw-image subscription in the viewer, no duplicated full-resolution debug topic.
# Exit and clean up if the camera, inference process, or GUI exits.
if [[ "$B53_SHOW_DEBUG" == 0 ]]; then
  echo "[B53] Headless mode; no viewer or SHM mailbox. Ctrl+C to stop."
elif [[ "${B54_LIVE:-0}" == 1 ]]; then
  native_args=(-p "stride:=${B54_STRIDE:-4}")
  if [[ "${B54_GEO_DIAGNOSTICS:-0}" == 1 ]]; then native_args+=(-p geometry_diagnostics:=true); fi
  if [[ "${B54_EXPERIMENTAL:-0}" == 1 || "$B53_MODE" == camera ]]; then native_args+=(-p experimental_geometry:=true); fi
  if [[ -n "$preview_path" ]]; then native_args+=(-p "preview_shm_path:=$preview_path"); fi
  if [[ "${B53_ASSUME_LEVEL:-0}" == 1 ]]; then native_args+=(-p assume_level:=true); fi
  if [[ -n "${B54_UP:-}" ]]; then native_args+=(-p "optical_up:=[${B54_UP}]"); fi
  if [[ -n "${B123_REQUIRED_PREFIX:-}" ]]; then
    start viewer "$B123_REQUIRED_PREFIX/lib/nvwa_br_tensorrt/br_b54_live" --ros-args "${native_args[@]}"
  else
    start viewer ros2 run nvwa_br_tensorrt br_b54_live --ros-args "${native_args[@]}"
  fi
elif [[ "$render_preview" == 1 ]]; then
  if [[ -n "$preview_path" ]]; then
    start viewer python3 -u scripts/b53_shm_view.py "$preview_path"
  else
    start viewer python3 -u scripts/b53_render_view.py
  fi
else
  start viewer python3 -u scripts/b53_view.py
fi
# Task diagnostics are now embedded in the rendered viewer; no extra terminal.
# Report the original exit before the EXIT trap stops the other children.
# Bash 5.1 (Ubuntu 22.04) supports wait -n -p.
ended=""
rc=0
wait -n -p ended "${pids[@]}" || rc=$?
name="unknown"
if [[ -n "${ended:-}" ]]; then
  name="${child_names[$ended]:-unknown}"
fi
echo "[B53] First child exited: $name (pid=${ended:-unknown}, code=$rc)" >&2
if [[ "$name" != viewer && "$rc" == 0 ]]; then rc=1; fi
exit "$rc"
