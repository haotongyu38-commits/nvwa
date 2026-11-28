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
  colcon build --symlink-install --packages-select nvwa_optical_tag --cmake-args "-DOpenCV_DIR=$opencv_dir"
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
  # Use same domain as the camera, configured in existing B54 YAML.
  values="$(python3 scripts/b54_bringup_config.py configs/bringup/b54_camera.yaml)"
  while IFS= read -r v; do [[ -n "$v" ]] && export "$v"; done <<< "$values"
  [[ "$ROS_DOMAIN_ID" != 22 ]] || { echo "BR camera domain must differ from TR demo domain 22"; exit 2; }
  ros2 pkg prefix isaac_ros_apriltag >/dev/null || { echo "Source your existing Isaac ROS overlay first."; exit 1; }
  prefix="$(ros2 pkg prefix nvwa_optical_tag)"
  test -x "$prefix/lib/nvwa_optical_tag/br_optical_receiver" || { echo "Rebuild optical package with Isaac ROS interfaces sourced."; exit 1; }
  pids=()
  cleanup(){
    trap - EXIT INT TERM
    for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
    wait || true
  }
  trap cleanup EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  setsid bash scripts/b54_camera.sh & pids+=("$!")
  setsid ros2 launch "$PWD/scripts/b54_csv_tag.launch.py" & pids+=("$!")
  rc=0; wait -n "${pids[@]}" || rc=$?; exit "$rc"
  ;;
*) echo "usage: bash scripts/b54_optical_demo.sh build|br|tr";exit 2;;
esac
