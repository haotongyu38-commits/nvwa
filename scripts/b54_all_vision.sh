#!/usr/bin/env bash
set -Eeuo pipefail
cd "$(dirname "$0")/.."
mode="${1:-run}"
cfg=configs/bringup/b54_aux_vision.yaml
if [[ "$mode" == build ]]; then
  exec bash scripts/b54_optical_demo.sh build
fi
if [[ "$mode" == rgb-build ]]; then
  exec bash scripts/b54_build.sh
fi
if [[ "$mode" == geometry-audit ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  set -u
  exec /usr/bin/python3 scripts/b54_geometry_audit.py "${@:2}"
fi
if [[ "$mode" == camera-probe ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  set -u
  exec /usr/bin/python3 scripts/b54_camera_timing.py "${@:2}"
fi
if [[ "$mode" == verify || "$mode" == verify-rgb ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  set -u
  exec /usr/bin/python3 scripts/b54_verify_runtime.py "$mode" "${@:2}"
fi
if [[ "$mode" == models ]]; then
  find /data/workspace -type f \( -name "*.pt" -o -name "*.onnx" -o -name "*.engine" \) 2>/dev/null | grep -Ei 'stone|mustika|logo|meic|volley|ball' || true
  exit 0
fi
if [[ "$mode" != run && "$mode" != prepare && "$mode" != rgb ]]; then
  echo "usage: bash scripts/b54_all_vision.sh [build|rgb-build|prepare|models|run|rgb|verify|verify-rgb|camera-probe|geometry-audit]" >&2; exit 2
fi
values="$(python3 - "$cfg" <<'PY'
import sys,yaml
from pathlib import Path
c=yaml.safe_load(Path(sys.argv[1]).read_text(encoding="utf-8"))
def put(k,v):
    s=str(v)
    if any(q in s for q in "\r\n\0"): raise ValueError("invalid configuration")
    print(k+"="+s)
for name in ("stone","logo"):
    a=c[name]
    if type(a["enabled"]) is not bool: raise ValueError(name+".enabled must be bool")
    p="B54_"+name.upper()+"_"
    if not a["enabled"]:
        put(p+"ENGINE","")
        continue
    for f in ("engine","onnx"):
        x=Path(a[f])
        if x.suffix!="."+f: raise ValueError(f"{name}.{f}: .{f} path required")
        put(p+f.upper(),x.resolve())
    put(p+"HZ",float(a["max_infer_hz"]))
    put(p+"CONF",float(a["confidence"]))
    if name=="stone":
        put(p+"RADIUS_M",float(a["radius_m"]))
        silhouette=a.get("silhouette_refinement",True)
        if type(silhouette) is not bool: raise ValueError("silhouette_refinement must be bool")
        put(p+"SILHOUETTE",int(silhouette))
    else:
        put(p+"SIZE",a["size"])
        put(p+"KPT_CONF",float(a["keypoint_confidence"]))
put("B54_AUX_BOX_MIN_FPS",float(c["performance"]["box_min_fps"]))
budget=c["performance"].get("gpu_admission_ms",10)
if type(budget) not in (int,float) or not 0<=budget<=20 or int(budget)!=budget: raise ValueError("gpu_admission_ms must be integer 0..20")
put("B54_AUX_GPU_ADMISSION_MS",int(budget))
for key,env in (("fast_gpu","B54_AUX_FAST_GPU"),("parallel_inference","B54_AUX_PARALLEL")):
    flag=c["performance"].get(key,True)
    if type(flag) is not bool: raise ValueError(key+" must be bool")
    put(env,int(flag))
rgb=c.get("rgb_camera",{})
driver=rgb.get("driver","external")
if driver not in ("external","v4l2"): raise ValueError("RGB driver must be external or v4l2")
put("B54_RGB_DRIVER",driver)
put("B54_RGB_V4L2_PARAMS",rgb.get("v4l2_params","configs/bringup/b54_rgb_v4l2.yaml"))
for k,d in (("image_topic","/br/rgb_only/image_raw"),("camera_info_topic","/br/rgb_only/camera_info")):
    v=rgb.get(k,d)
    if not isinstance(v,str) or not v.startswith("/") or any(ch.isspace() for ch in v): raise ValueError("invalid RGB topic: "+k)
    put("B54_RGB_"+("IMAGE_TOPIC" if k=="image_topic" else "INFO_TOPIC"),v)
domain=rgb.get("ros_domain_id",21)
if type(domain) is not int or not 0<=domain<=232: raise ValueError("invalid RGB ROS domain")
put("B54_RGB_DOMAIN",domain)
PY
)" || exit 2
while IFS= read -r v; do [[ -z "$v" ]] || export "$v"; done <<< "$values"
if [[ -z "${B54_STONE_ENGINE:-}" && -z "${B54_LOGO_ENGINE:-}" ]]; then
  echo "[B54] Both auxiliary models are disabled." >&2; exit 2
fi
find_trtexec(){
  local t
  t="$(command -v trtexec || true)"
  if [[ -n "$t" ]]; then printf '%s\n' "$t"; return; fi
  for t in "${TENSORRT_ROOT:-/nonexistent}/bin/trtexec" /usr/local/TensorRT-10.13.2.6/bin/trtexec /usr/src/tensorrt/bin/trtexec; do
    if [[ -x "$t" ]]; then printf '%s\n' "$t"; return; fi
  done
  echo "[B54] trtexec not found; use your existing TensorRT 10 installation." >&2; return 1
}
prepare(){
  local label="$1" engine="$2" onnx="$3" t temp
  [[ -n "$engine" ]] || return 0
  if [[ -s "$engine" ]]; then echo "[B54] $label engine: $engine"; return; fi
  [[ ! -e "$engine" ]] || { echo "[B54] Empty engine exists, refusing to overwrite: $engine" >&2; return 1; }
  [[ -s "$onnx" ]] || { echo "[B54] $label model missing: $engine and $onnx" >&2; echo "[B54] Locate existing weights: bash scripts/b54_all_vision.sh models" >&2; echo "[B54] Put best.pt in models/b54/$label and run: python scripts/b54_export_models.py $label. Alternatively set actual paths in $cfg, or disable this model." >&2; return 1; }
  t="$(find_trtexec)" || return 1
  mkdir -p -- "$(dirname "$engine")"
  temp="$(mktemp --suffix=.engine "$(dirname "$engine")/.b54-$label.XXXXXXXX")"
  echo "[B54] Export $label TensorRT FP16: $onnx"
  if ! "$t" "--onnx=$onnx" "--saveEngine=$temp" --fp16 --skipInference || [[ ! -s "$temp" ]]; then rm -f -- "$temp"; return 1; fi
  if ! ln -- "$temp" "$engine"; then rm -f -- "$temp"; return 1; fi
  rm -f -- "$temp"
}
prepare stone "${B54_STONE_ENGINE:-}" "${B54_STONE_ONNX:-}"
prepare logo "${B54_LOGO_ENGINE:-}" "${B54_LOGO_ONNX:-}"
if [[ "$mode" == prepare ]]; then exit 0; fi
set +u
source /opt/ros/humble/setup.bash
source install/setup.bash
set -u
prefix="$(ros2 pkg prefix nvwa_br_tensorrt)"
[[ "$(realpath "$prefix")" == "$(realpath "$PWD/install/nvwa_br_tensorrt")" || "$(realpath "$prefix")" == "$(realpath "$PWD/install")" ]] || { echo "[B54] Wrong workspace overlay: $prefix; rebuild this checkout." >&2; exit 1; }
export B54_AUX_SESSION="$(cat /proc/sys/kernel/random/uuid)"
if [[ "$mode" == rgb ]]; then audit_mode=verify-rgb; else audit_mode=verify; fi
/usr/bin/python3 scripts/b54_verify_runtime.py "$audit_mode" --preflight
[[ -x "$prefix/lib/nvwa_br_tensorrt/br_b54_aux_check" ]] || { echo "[B54] Run: bash scripts/b54_all_vision.sh build" >&2; exit 1; }
"$prefix/lib/nvwa_br_tensorrt/br_b54_aux_check"
if [[ "$mode" == rgb ]]; then
  export ROS_DOMAIN_ID="$B54_RGB_DOMAIN"
  export B54_AUX_STANDALONE=1
  for exe in br_b54_rgb_aux br_b54_aux_view; do
    [[ -x "$prefix/lib/nvwa_br_tensorrt/$exe" ]] || { echo "[B54] Missing $exe; run rgb-build first." >&2; exit 1; }
  done
  if [[ "$B54_RGB_DRIVER" == v4l2 ]]; then
    ros2 pkg prefix v4l2_camera >/dev/null || { echo "[B54] Optional driver missing: ros-humble-v4l2-camera" >&2; exit 1; }
    [[ -r "$B54_RGB_V4L2_PARAMS" ]] || { echo "[B54] Missing V4L2 YAML: $B54_RGB_V4L2_PARAMS" >&2; exit 1; }
  fi
  raw_dir="$(mktemp -d /dev/shm/nvwa-rgb-aux.XXXXXXXX)"
  export B54_RAW_PREVIEW_SHM="$raw_dir/rgb"
  pids=()
  cleanup(){
    trap - EXIT INT TERM
    for p in "${pids[@]}"; do kill "$p" 2>/dev/null || true; done
    for p in "${pids[@]}"; do wait "$p" 2>/dev/null || true; done
    rm -f -- "$B54_RAW_PREVIEW_SHM"
    rmdir -- "$raw_dir" || true
  }
  trap cleanup EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  echo "[B54] RGB-only: $B54_RGB_IMAGE_TOPIC + $B54_RGB_INFO_TOPIC | domain $ROS_DOMAIN_ID"
  if [[ "$B54_RGB_DRIVER" == v4l2 ]]; then
    driver_prefix="$(ros2 pkg prefix v4l2_camera)"
    "$driver_prefix/lib/v4l2_camera/v4l2_camera_node" --ros-args --params-file "$B54_RGB_V4L2_PARAMS" -r __ns:=/br/rgb_only -r image_raw:="$B54_RGB_IMAGE_TOPIC" -r camera_info:="$B54_RGB_INFO_TOPIC" & pids+=("$!")
  else
    echo "[B54] Start exactly one external RGB camera driver publishing those topics."
  fi
  "$prefix/lib/nvwa_br_tensorrt/br_b54_rgb_aux" & pids+=("$!")
  "$prefix/lib/nvwa_br_tensorrt/br_b54_aux_view" & pids+=("$!")
  rc=0; wait -n "${pids[@]}" || rc=$?; exit "$rc"
fi
unset B54_AUX_STANDALONE
exec bash scripts/b54_camera.sh "${2:-configs/bringup/b54_camera.yaml}"
