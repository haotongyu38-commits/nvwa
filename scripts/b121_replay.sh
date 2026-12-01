#!/usr/bin/env bash
# Experimental camera-free ROS2 Humble bag replay. Does not start D455.
# Usage: bash scripts/b121_replay.sh BAG_DIRECTORY OUTPUT_DIRECTORY [RATE]
# Use a clean shell; test both modes sequentially with identical rate/input.
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
[[ "$(git branch --show-current)" == b121 ]] || { echo "Use b121 checkout." >&2; exit 2; }
[[ $# -ge 2 && $# -le 3 ]] || { echo "Usage: $0 BAG_DIRECTORY OUTPUT_DIRECTORY [RATE]" >&2; exit 2; }
bag="$(realpath -- "$1")"; out="$(realpath -m -- "$2")"; rate="${3:-0.5}"
[[ -d "$bag" && -f "$bag/metadata.yaml" ]] || { echo "Pass the bag directory containing metadata.yaml, not a db3 file." >&2; exit 2; }
[[ ! -e "$out" ]] || { echo "Output already exists: $out" >&2; exit 2; }
for name in AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH; do
  value="${!name:-}"
  [[ ! "$value" =~ /data/workspace/nvwa_b(53|54|55|56|_test)(/|:|$) ]] ||
    { echo "Old NVWA overlay in $name; use a clean shell." >&2; exit 2; }
done
source /opt/ros/humble/setup.bash
source "$root/install/local_setup.bash"
[[ "$(ros2 pkg prefix nvwa_br_tensorrt)" == "$root/install/"* || "$(ros2 pkg prefix nvwa_br_tensorrt)" == "$root/install" ]] ||
  { echo "Wrong pipeline overlay" >&2; exit 2; }
# Check actual metadata; refuse guessed remaps or missing calibration.
python3 - "$bag/metadata.yaml" "$rate" <<'PY'
import sys, math, yaml
rate=float(sys.argv[2])
if not math.isfinite(rate) or not 0 < rate <= 1:
    raise SystemExit("rate must be in (0,1]")
m=yaml.safe_load(open(sys.argv[1]))["rosbag2_bagfile_information"]
topics={r["topic_metadata"]["name"]:(r["topic_metadata"]["type"], r["message_count"])
        for r in m["topics_with_message_count"]}
required={"/br/wrist/color/image_raw":"sensor_msgs/msg/Image",
          "/br/wrist/aligned_depth_to_color/image_raw":"sensor_msgs/msg/Image",
          "/br/wrist/color/camera_info":"sensor_msgs/msg/CameraInfo"}
for name,typ in required.items():
    if name not in topics or topics[name][0]!=typ or topics[name][1]<=0:
        print("Available topics:",topics)
        raise SystemExit("Missing or mismatched RGB-D input: "+name+"; no guessed remap")
    print(name,topics[name])
PY
mkdir -p "$out"
ros2 bag info "$bag" > "$out/bag_info.txt"
config="$root/configs/bringup/b56_r9.yaml"
values="$(python3 scripts/b54_bringup_config.py "$config")"
while IFS= read -r assignment; do [[ -n "$assignment" ]] && export "$assignment"; done <<< "$values"
# Dedicated domain, no simultaneous live camera or other replay.
export ROS_DOMAIN_ID="${B121_REPLAY_DOMAIN:-121}" B54_CAMERA_CONFIG="$config"
export B56_ENABLE_IMU=0 B121_TRACKING="${B121_TRACKING:-0}" B54_LIVE=1 B54_OLD_GEOMETRY=1
unset B54_STONE_ENGINE B54_LOGO_ENGINE B54_AUX_SESSION B54_DEBUG_SUPERVISOR
for file in "$POSE_ENGINE" "$SEG_ENGINE" "$B56_ROI_ENGINE"; do
  [[ -r "$file" ]] || { echo "Missing engine: $file" >&2; exit 2; }
done
existing="$(timeout 5s ros2 node list --no-daemon)"
[[ -z "$existing" ]] || { echo "Replay domain is not empty: $existing" >&2; exit 2; }
printf 'commit=%s\nrate=%s\ntracking=%s\nbag=%s\ndomain=%s\n' "$(git rev-parse HEAD)" "$rate" "$B121_TRACKING" "$bag" "$ROS_DOMAIN_ID" > "$out/run.txt"
sha256sum "$POSE_ENGINE" "$SEG_ENGINE" "$B56_ROI_ENGINE" "$config" > "$out/config_and_engines.sha256"
pids=()
cleanup(){
  trap - EXIT INT TERM
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done
  sleep 2
  for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# Isolate each run's recorder rotation files.
setsid /usr/bin/python3 scripts/b54_debug_capture.py "$out/session.jsonl.gz" > "$out/capture.log" 2>&1 &
rec=$!;pids+=("$rec")
setsid ros2 run nvwa_br_tensorrt br_tensorrt_box_pipeline --ros-args \
  -p use_sim_time:=true -p image_topic:=/br/wrist/color/image_raw \
  -p pose_engine_path:="$POSE_ENGINE" -p seg_engine_path:="$SEG_ENGINE" \
  -p pose_confidence:="$B53_POSE_CONFIDENCE" -p seg_confidence:="$B53_SEG_CONFIDENCE" \
  -p max_frame_age_s:="$B53_MAX_FRAME_AGE" -p rgbd_sync_tolerance_ms:="$B53_SYNC_MS" \
  -p preprocess_threads:="$B53_PREPROCESS_THREADS" \
  -p publish_debug_image:=false -p depth_preview:=true -p render_preview:=true \
  > "$out/pipeline.log" 2>&1 &
pipeline=$!;pids+=("$pipeline")
ready=0
for ((i=0;i<30;i++)); do
  kill -0 "$pipeline" && kill -0 "$rec" || { echo "Pipeline/recorder failed; inspect $out" >&2; exit 1; }
  if grep -q 'Box pipeline ready' "$out/pipeline.log" && grep -q 'Debug recorder READY' "$out/capture.log"; then ready=1;break;fi
  sleep 1
done
[[ "$ready" == 1 ]] || { echo "Startup not ready; inspect $out" >&2; exit 1; }
# Headless: geometry and raw evidence only. GUI-panel metrics are unavailable
# until a separate sim-time viewer path has been validated. No live FPS claim.
setsid ros2 bag play "$bag" --clock 100 --rate "$rate" --topics \
  /br/wrist/color/image_raw /br/wrist/aligned_depth_to_color/image_raw /br/wrist/color/camera_info \
  > "$out/play.log" 2>&1 &
player=$!;pids+=("$player")
wait "$player"
sleep 2
kill -0 "$pipeline" && kill -0 "$rec" || { echo "Pipeline/recorder terminated; inspect $out" >&2; exit 1; }
echo "Replay player exited; inspect actual capture coverage, timestamp compatibility and pipeline errors before baseline comparison: $out"
