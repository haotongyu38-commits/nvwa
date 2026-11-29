#!/usr/bin/env bash
# Record actual acquisition inputs and diagnostic outputs; replay only inputs.
set -Eeuo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
mode="${1:-}"; bag="${2:-}"
[[ -n "$bag" && ( "$mode" == record || "$mode" == replay || "$mode" == info ) ]] || { echo "Usage: bash scripts/c_joint_bag.sh record|replay|info BAG [--calibration FILE --identity FILE]"; exit 2; }
shift 2
cal=""; identity=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --calibration) cal="${2:?missing file}";shift 2;;
    --identity) identity="${2:?missing file}";shift 2;;
    *) echo "Unknown argument $1" >&2;exit 2;;
  esac
done
set +u
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=21
inputs=(/br/c_joint/rgb_header /br/c_joint/depth_header /br/c_joint/optical_targets /aft_mapped_to_init /br/localization/health)
raw=(/livox/lidar /livox/imu /livox/lidar/pointcloud /br/wrist/color/image_raw /br/wrist/color/camera_info /br/wrist/aligned_depth_to_color/image_raw /br/wrist/aligned_depth_to_color/camera_info /tf /tf_static)
outputs=(/br/c_joint/spatial_result /br/c_joint/spatial_counters /br/diagnostics/b53_task_preview /br/localization/registration_evidence)
case "$mode" in
info) exec ros2 bag info "$bag";;
record)
  [[ ! -e "$bag" ]] || { echo "Refuse overwrite: $bag" >&2;exit 2; }
  echo "Recording raw images/depth/clouds can be large. Ctrl-C cleanly closes bag."
  exec ros2 bag record -o "$bag" "${inputs[@]}" "${raw[@]}" "${outputs[@]}";;
replay)
  [[ -f "$bag/metadata.yaml" ]] || { echo "Not a rosbag2 directory" >&2;exit 2; }
  # Replay is isolated on domain 23; never replay into a live BR domain.
  export ROS_DOMAIN_ID=23 C_JOINT_REPLAY=1
  unset B54_C_CALIBRATION
  if [[ -n "$cal" ]]; then
    [[ -n "$identity" ]] || { echo "Replay calibration requires recorded rig identity" >&2;exit 2; }
    B54_C_CALIBRATION="$(/usr/bin/python3 scripts/c_joint_calibration.py "$cal" --identity "$identity")" || exit 2
    export B54_C_CALIBRATION
  fi
  /usr/bin/python3 - "$bag/metadata.yaml" <<'PY'
import sys,yaml
d=yaml.safe_load(open(sys.argv[1]))["rosbag2_bagfile_information"]
names={x["topic_metadata"]["name"] for x in d["topics_with_message_count"] if x["message_count"]>0}
needed={"/br/c_joint/rgb_header","/br/c_joint/optical_targets","/aft_mapped_to_init","/br/localization/health"}
if not needed<=names:raise SystemExit("Missing recorded fusion inputs: "+str(sorted(needed-names)))
PY
  pids=()
  cleanup(){ trap - EXIT INT TERM;for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true;done;wait || true; }
  trap cleanup EXIT;trap 'exit 130' INT;trap 'exit 143' TERM
  setsid /usr/bin/python3 scripts/c_joint_spatial.py --ros-args -p use_sim_time:=true & pids+=("$!")
  sleep 1
  echo "Replay domain 23; no camera or LIO drivers, no robot; only recorded fusion inputs. NOT live certification."
  setsid ros2 bag play "$bag" --clock --topics "${inputs[@]}" & player=$!;pids+=("$player")
  wait "$player"
  sleep .3
  ;;
esac
