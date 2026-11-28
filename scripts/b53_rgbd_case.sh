#!/usr/bin/env bash
# Capture repeatable sensor inputs. Replay uses a separate ROS domain and never starts actuators.
set -Eeuo pipefail
cd "$(dirname "$0")/.."
set +u
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u
base=/data/workspace/nvwa_update/r9/runs
pose="${POSE_ENGINE:-$base/r9_pose_v1_5_ft/weights/best.engine}"
seg="${SEG_ENGINE:-$base/r9_seg_v1_5_ft/weights/best.engine}"
topics=(/br/wrist/color/image_raw /br/wrist/aligned_depth_to_color/image_raw /br/wrist/color/camera_info /tf /tf_static)
usage(){ echo "Usage: $0 record /absolute/new_case_dir | replay /absolute/case_dir"; exit 2; }
[[ $# == 2 && "$2" == /* ]] || usage
case_dir="$2"
for f in "$pose" "$seg"; do [[ -r "$f" ]] || { echo "Missing engine: $f" >&2; exit 1; }; done
case "$1" in
record)
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-21}"
  mkdir -- "$case_dir"
  {
    date -Iseconds
    git rev-parse HEAD
    git status --short
    printf 'ROS_DOMAIN_ID=%s\n' "$ROS_DOMAIN_ID"
    printf 'B53_ASSUME_LEVEL=%s\nB53_ASSUME_SPLIT_MODEL=%s\n' "${B53_ASSUME_LEVEL:-UNRECORDED}" "${B53_ASSUME_SPLIT_MODEL:-UNRECORDED}"
    sha256sum "$pose" "$seg"
  } > "$case_dir/manifest.txt"
  timeout 8s ros2 param dump /br/wrist > "$case_dir/camera_params.yaml" || echo "Camera params unavailable" >&2
  printf 'case,expected_base_bottom,expected_middle,expected_top_up,notes\n' > "$case_dir/truth_template.csv"
  echo "Record raw RGB-D and diagnostics; Ctrl+C to finish the bag. Fill in truth_template.csv independently."
  ros2 bag record -o "$case_dir/bag" "${topics[@]}" \
    /br/diagnostics/b53_task_preview /br/diagnostics/box_pipeline_stats
  ;;
replay)
  [[ -f "$case_dir/bag/metadata.yaml" ]] || { echo "Missing bag metadata" >&2; exit 1; }
  export ROS_DOMAIN_ID="${B53_REPLAY_DOMAIN:-71}"
  [[ "$ROS_DOMAIN_ID" != 21 ]] || { echo "Replay must not run in live domain 21" >&2; exit 1; }
  export B53_SHOW_DEBUG=0 B53_CONSOLE_STATS=0
  export B53_ASSUME_LEVEL="${B53_ASSUME_LEVEL:-0}"
  export B53_ASSUME_SPLIT_MODEL="${B53_ASSUME_SPLIT_MODEL:-1}"
  echo "Replay domain $ROS_DOMAIN_ID (use an unused domain). No camera, no controller."
  setsid ros2 run nvwa_br_tensorrt br_tensorrt_box_pipeline --ros-args \
    -p use_sim_time:=true -p image_topic:=/br/wrist/color/image_raw \
    -p pose_engine_path:="$pose" -p seg_engine_path:="$seg" \
    -p publish_debug_image:=false -p render_preview:=true -p depth_preview:=true &
  pid=$!
  trap 'kill -INT -- "-$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  sleep 3
  kill -0 "$pid"
  # Do not play recorded outputs back into the same live inference topics.
  ros2 bag play "$case_dir/bag" --clock 100 --topics "${topics[@]}"
  ;;
*) usage ;;
esac
