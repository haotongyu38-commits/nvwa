#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
cfg="$PWD/nvwa_optical_tag/config/csv_demo.yaml"
csv="$PWD/nvwa_optical_tag/config/messages.csv"
case "${1:-}" in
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
*) echo "usage: bash scripts/b54_optical_demo.sh br|tr";exit 2;;
esac
