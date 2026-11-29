#!/usr/bin/env bash
# Isolated C desktop integration: no Nav2/control or TR network.
set -Eeuo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
root="$PWD"
mode="${1:-}"
if [[ $# -gt 0 ]]; then shift; fi
profile=""
calibration=""
identity=""
seconds=20
fixed_track=""
level=1
model_source="/data/workspace/nvwa_b54/models/b54"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --profile) profile="${2:?missing profile}"; shift 2;;
    --calibration) calibration="${2:?missing calibration file}"; shift 2;;
    --identity) identity="${2:?missing current identity file}"; shift 2;;
    --seconds) seconds="${2:?missing seconds}"; shift 2;;
    --fixed-track) fixed_track="${2:?missing track id}"; shift 2;;
    --level) level="${2:?missing level}"; shift 2;;
    --source) model_source="${2:?missing source}"; shift 2;;
    *) echo "Unknown argument: $1" >&2; exit 2;;
  esac
done
if [[ "$mode" == help || -z "$mode" ]]; then
  echo "Usage: bash scripts/c_joint.sh models [--source DIR] | build | dry-run --profile NAME | lidar --profile NAME | vision | run --profile NAME [--calibration FILE --identity FILE] | verify [--seconds 20 --level 1|2|3 --fixed-track ID]"
  exit 0
fi
if [[ "$mode" == models ]]; then exec /usr/bin/python3 scripts/c_joint_models.py sync --source "$model_source"; fi
[[ "$level" =~ ^[123]$ ]] || { echo "level must be 1, 2, or 3" >&2; exit 2; }
if [[ ! -r /opt/ros/humble/setup.bash ]]; then echo "ROS 2 Humble missing" >&2; exit 1; fi
set +u
source /opt/ros/humble/setup.bash
set -u
export ROS_DOMAIN_ID="$(/usr/bin/python3 -c 'import yaml; print(yaml.safe_load(open("configs/bringup/b54_camera.yaml"))["ros_domain_id"])')"
[[ "$ROS_DOMAIN_ID" == 21 ]] || { echo "C desktop requires BR domain 21" >&2; exit 2; }
export ROS_LOCALHOST_ONLY=1
check_overlay(){
  local pkg="$1" prefix
  if prefix="$(ros2 pkg prefix "$pkg" 2>/dev/null)"; then
    case "$(realpath "$prefix")" in "$root/install"|"$root/install/"*) ;; *) echo "Wrong NVWA overlay ($pkg): $prefix; open clean shell" >&2; return 1;; esac
  fi
}
for pkg in nvwa_interfaces nvwa_common nvwa_br_tensorrt nvwa_lidar_bringup; do check_overlay "$pkg"; done
if [[ "$mode" == build ]]; then
  # The external Isaac ROS overlay may be sourced by the caller; never an A/B NVWA overlay.
  ros2 pkg prefix isaac_ros_apriltag_interfaces >/dev/null || { echo "Source your external Isaac ROS overlay first (not A or B workspace)." >&2; exit 1; }
  colcon build --symlink-install --packages-up-to nvwa_lidar_bringup livox_ros_driver2 point_lio_adapter nvwa_localization_health nvwa_br_tensorrt --cmake-args -DNVWA_BUILD_TENSORRT=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
  bash scripts/b54_all_vision.sh build
  exit
fi
[[ -r install/setup.bash ]] || { echo "Run bash scripts/c_joint.sh build first" >&2; exit 1; }
set +u
source install/setup.bash
set -u
for pkg in nvwa_interfaces nvwa_common nvwa_br_tensorrt nvwa_lidar_bringup; do check_overlay "$pkg"; done
if [[ "$mode" == verify ]]; then
  report_dir="$(mktemp -d /tmp/nvwa-c-verify.XXXXXXXX)"
  vision_rc=0; probe_rc=0
  bash scripts/b54_all_vision.sh verify --seconds "$seconds" >"$report_dir/vision.log" 2>&1 &
  vp=$!
  trap 'kill "$vp" 2>/dev/null || true' EXIT
  args=(--seconds "$seconds" --out "$report_dir/probe.json")
  if [[ -n "$fixed_track" ]]; then args+=(--fixed-track "$fixed_track"); fi
  /usr/bin/python3 scripts/c_joint_probe.py "${args[@]}" || probe_rc=$?
  wait "$vp" || vision_rc=$?
  trap - EXIT
  cat "$report_dir/vision.log"
  accept_rc=0
  /usr/bin/python3 - "$report_dir" "$vision_rc" "$level" <<'PY' || accept_rc=$?
import json,sys
from pathlib import Path
from scripts.c_joint_acceptance import assess
p=Path(sys.argv[1]);f=p/"probe.json"
d=json.loads(f.read_text()) if f.is_file() else {}
result=assess(d.get("sensor_counts",{}),int(sys.argv[2]),d.get("live"),streams=d.get("streams"),window_seconds=d.get("window_seconds"))
(p/"acceptance.json").write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
key=["L1_concurrent","L2_live_fusion","L3_spatial_accuracy"][int(sys.argv[3])-1]
raise SystemExit(0 if result[key]["status"]=="PASS" else 2 if result[key]["status"] in ("NOT_RUN","REVIEW_REQUIRED") else 1)
PY
  echo "[C] report=$report_dir; vision rc=$vision_rc; probe rc=$probe_rc"
  if [[ "$vision_rc" != 0 ]]; then exit "$vision_rc"; fi
  if [[ "$probe_rc" != 0 ]]; then exit "$probe_rc"; fi
  exit "$accept_rc"
fi
if [[ "$mode" == vision ]]; then
  /usr/bin/python3 scripts/c_joint_models.py check
  unset B54_C_JOINT B54_C_CALIBRATION
  exec bash scripts/b54_all_vision.sh
fi
if [[ "$mode" != run && "$mode" != lidar && "$mode" != dry-run ]]; then echo "Unknown mode: $mode" >&2; exit 2; fi
[[ -n "$profile" ]] || { echo "Explicit --profile required (mid360 / confirmed mid360_19)" >&2; exit 2; }
[[ "$profile" == mid360 || "$profile" == mid360_19 ]] || { echo "C joint supports one MID360 at the calibrated mount only" >&2; exit 2; }
if [[ "$mode" == dry-run ]]; then
  exec ros2 launch nvwa_lidar_bringup lidar_driver.launch.py profile:="$profile" dry_run:=true
fi
# Check source and installed profile (symlink install or rebuilt) before starting.
ros2 run nvwa_lidar_bringup lidar_netcheck.py --profile "$profile"
# Strict exact host check; the A netcheck permits a merely overlapping subnet.
export C_PROFILE="$profile"
/usr/bin/python3 - <<'PY'
import os, json, subprocess, yaml, ipaddress
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
p=Path(get_package_share_directory("nvwa_lidar_bringup"))/"config/lidar_profiles.yaml"
d=yaml.safe_load(p.read_text())["profiles"][os.environ["C_PROFILE"]]
host=d["host_ip"]; lidar=d["lidar_ip"]
from scripts.c_joint_lidar_config import valid_pair
rows=json.loads(subprocess.check_output(["ip","-j","-4","addr","show"],text=True))
valid_pair(host,lidar,[f"{a['local']}/{a['prefixlen']}" for row in rows for a in row.get("addr_info",[]) if a.get("family")=="inet"])
subprocess.run(["ping","-I",host,"-c","1","-W","2",lidar],check=True)
PY
export B54_C_JOINT=1
unset B54_C_CALIBRATION
if [[ -n "$calibration" ]]; then
  [[ -n "$identity" ]] || { echo "Calibration requires --identity current-rig.json" >&2; exit 2; }
  B54_C_CALIBRATION="$(/usr/bin/python3 scripts/c_joint_calibration.py "$calibration" --identity "$identity" --live)" || exit 2
  export B54_C_CALIBRATION
  echo "[C] User-supplied fixed-mount calibration accepted for local tracking experiment; physical validation NOT_RUN."
else
  echo "[C] EXTRINSIC_UNKNOWN: local optical tracking only; no fake TF, no global binding."
fi
pids=()
cleanup(){
  trap - EXIT INT TERM
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start(){ setsid "$@" & pids+=("$!"); }
start ros2 launch nvwa_lidar_bringup lidar_driver.launch.py profile:="$profile" preflight:=false
pointlio_cfg="$(ros2 pkg prefix --share point_lio)/config/mid360.yaml"
[[ -r "$pointlio_cfg" ]] || { echo "Missing Point-LIO config" >&2; exit 1; }
# Desk rig has no chassis or measured robot extrinsics. Use raw IMU-state LIO only.
start ros2 run point_lio pointlio_mapping --ros-args --params-file "$pointlio_cfg" -p prior_pcd.enable:=false -p publish.tf_send_en:=false -p pcd_save.pcd_save_en:=false
start ros2 run point_lio_adapter point_lio_adapter_node --ros-args -p mode:=odom_only -p odom_topic:=/aft_mapped_to_init
start ros2 run nvwa_localization_health nvwa_localization_health_node --ros-args -p require_global_localization:=false
if [[ "$mode" == run ]]; then
  /usr/bin/python3 scripts/c_joint_models.py check
  start /usr/bin/python3 scripts/c_joint_spatial.py
  start bash scripts/b54_all_vision.sh
fi
echo "[C] domain=$ROS_DOMAIN_ID localhost-only; odom-only, no Nav2, no motor control, no global certification."
rc=0
wait -n "${pids[@]}" || rc=$?
echo "[C] A child exited ($rc); stopping this test's processes." >&2
exit "$rc"
