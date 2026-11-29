#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
cfg="$PWD/nvwa_optical_tag/config/csv_demo.yaml"
csv="$PWD/nvwa_optical_tag/config/messages.csv"
case "${1:-}" in
build)
  if ! ros2 pkg prefix isaac_ros_apriltag_interfaces >/dev/null 2>&1; then
    echo "Source the Isaac ROS overlay before building BR receiver." >&2
    exit 1
  fi
  opencv_dir="$(python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["b54_optical_build"]["ros__parameters"]["opencv_dir"])' "$cfg")"
  [[ -f "$opencv_dir/OpenCVConfig.cmake" ]] || { echo "Invalid OpenCV path in csv_demo.yaml: $opencv_dir" >&2; exit 1; }
  # Rebuild both the clean RGB SHM producer and optical consumer.
  bash scripts/b54_build.sh
  source install/setup.bash
  colcon build --symlink-install --packages-select nvwa_optical_tag --cmake-args "-DOpenCV_DIR=$opencv_dir" -DCMAKE_BUILD_TYPE=RelWithDebInfo
  source install/setup.bash
  prefix="$(ros2 pkg prefix nvwa_optical_tag)"
  for exe in tr_csv_screen br_optical_receiver br_apriltag_preview; do
    test -x "$prefix/lib/nvwa_optical_tag/$exe" || { echo "Missing $exe; check OpenCV aruco/highgui and Isaac interfaces." >&2; exit 1; }
  done
  ;;
tr)
  export ROS_DOMAIN_ID=22
  prefix="$(ros2 pkg prefix nvwa_optical_tag)"
  test -x "$prefix/lib/nvwa_optical_tag/tr_csv_screen" || { echo "Build tr_csv_screen with OpenCV aruco/highgui first"; exit 1; }
  exec ros2 run nvwa_optical_tag tr_csv_screen --ros-args --params-file "$cfg" -p csv_path:="$csv"
  ;;
br)
  # One shared config for camera and optical launch, including custom paths.
  camera_config="$(realpath -- "${2:-configs/bringup/b54_camera.yaml}")"
  export B54_CAMERA_CONFIG="$camera_config"
  values="$(python3 scripts/b54_bringup_config.py "$camera_config")" || exit 2
  while IFS= read -r v; do [[ -n "$v" ]] && export "$v"; done <<< "$values"
  if [[ "${B54_HEADLESS:-0}" == 1 ]]; then export B53_SHOW_DEBUG=0; fi
  [[ "$ROS_DOMAIN_ID" != 22 ]] || { echo "BR camera domain must differ from TR demo domain 22"; exit 2; }
  ros2 pkg prefix isaac_ros_apriltag >/dev/null || { echo "Source your existing Isaac ROS overlay first."; exit 1; }
  prefix="$(ros2 pkg prefix nvwa_optical_tag)"
  [[ "$(realpath "$prefix")" == "$(realpath "$PWD/install/nvwa_optical_tag")" || "$(realpath "$prefix")" == "$(realpath "$PWD/install")" ]] || { echo "[B54] Wrong optical workspace overlay: $prefix" >&2; exit 1; }
  for exe in br_optical_receiver br_apriltag_preview; do
    test -x "$prefix/lib/nvwa_optical_tag/$exe" || { echo "[B54] Missing $exe. Run: bash scripts/b54_optical_demo.sh build" >&2; exit 1; }
  done
  [[ "$B54_MODE" == dual || "$B54_MODE" == compare ]] || { echo "[B54] Joint SHM preview needs dual/compare; use --box-only for geometry." >&2; exit 2; }
  if [[ -n "${B54_STONE_ENGINE:-}" || -n "${B54_LOGO_ENGINE:-}" ]]; then
    [[ -n "${B54_AUX_SESSION:-}" ]] || { echo "[B54] Start enabled auxiliary models through b54_all_vision.sh." >&2; exit 2; }
  fi
  raw_preview_dir=""
  unset B54_RAW_PREVIEW_SHM
  if [[ "$B53_SHOW_DEBUG" == 1 ]]; then
    raw_preview_dir="$(mktemp -d /dev/shm/nvwa-optical.XXXXXXXX)"
    export B54_RAW_PREVIEW_SHM="$raw_preview_dir/rgb"
  fi
  pids=()
  debug_pid=""
  cleanup(){
    trap - EXIT INT TERM
    for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
    if [[ -n "$debug_pid" ]]; then kill -TERM "$debug_pid" 2>/dev/null || true; fi
    wait || true
    if [[ -n "$raw_preview_dir" ]]; then rm -f -- "$raw_preview_dir/rgb"; rmdir -- "$raw_preview_dir" || true; fi
  }
  trap cleanup EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  echo "[B54] JOINT BR: box + CUDA AprilTag + shared-memory live preview (domain $ROS_DOMAIN_ID)"
  if [[ "${B54_JITTER_AUDIT:-0}" == 1 ]]; then
    setsid /usr/bin/python3 scripts/b54_debug_record.py --config "$camera_config" &
    debug_pid="$!"
  fi
  setsid bash scripts/b54_camera.sh --box-only "$camera_config" & pids+=("$!"); box_pid="$!"
  setsid ros2 launch "$PWD/scripts/b54_csv_tag.launch.py" & pids+=("$!"); optical_pid="$!"
  if [[ "$B53_SHOW_DEBUG" == 1 ]]; then
    echo "[B54] One combined Stone/Logo/AprilTag window; Box remains independent."
  else
    echo "[B54] Headless: Box, Stone, Logo, AprilTag detector and receiver; no viewers or preview SHM."
  fi
  rc=0; ended=""; wait -n -p ended "${pids[@]}" || rc=$?
  if [[ "$ended" == "$optical_pid" ]]; then echo "[B54] AprilTag launch exited (status $rc)." >&2
  elif [[ "$ended" == "$box_pid" ]]; then echo "[B54] Box launch exited (status $rc)." >&2; fi
  exit "$rc"
  ;;
*) echo "usage: bash scripts/b54_optical_demo.sh build|br|tr";exit 2;;
esac
