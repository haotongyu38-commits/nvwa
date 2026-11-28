#!/usr/bin/env bash
set -Eeuo pipefail
cd "$(dirname "$0")/.."
mode="${1:-run}"
cfg=configs/bringup/b54_aux_vision.yaml
if [[ "$mode" == build ]]; then
  exec bash scripts/b54_optical_demo.sh build
fi
if [[ "$mode" != run && "$mode" != prepare ]]; then
  echo "usage: bash scripts/b54_all_vision.sh [build|prepare|run]" >&2; exit 2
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
        if not x.is_absolute() or x.suffix!="."+f: raise ValueError(f"{name}.{f}: absolute .{f} path required")
        put(p+f.upper(),x)
    put(p+"HZ",float(a["max_infer_hz"]))
    put(p+"CONF",float(a["confidence"]))
    if name=="stone": put(p+"RADIUS_M",float(a["radius_m"]))
    else:
        put(p+"SIZE",a["size"])
        put(p+"KPT_CONF",float(a["keypoint_confidence"]))
put("B54_AUX_BOX_MIN_FPS",float(c["performance"]["box_min_fps"]))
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
  [[ -s "$onnx" ]] || { echo "[B54] $label model missing: $engine and $onnx; configure $cfg" >&2; return 1; }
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
[[ -x "$prefix/lib/nvwa_br_tensorrt/br_b54_aux_check" ]] || { echo "[B54] Run: bash scripts/b54_all_vision.sh build" >&2; exit 1; }
"$prefix/lib/nvwa_br_tensorrt/br_b54_aux_check"
exec bash scripts/b54_camera.sh
