#!/usr/bin/env bash
set -Eeuo pipefail
if [[ $# -lt 1 || $# -gt 2 ]]; then
  echo "Usage: $0 /absolute/path/to/br_vision_stack.yaml [log_dir]" >&2
  exit 2
fi
PARAMS="$(realpath "$1")"
[[ -f "$PARAMS" ]] || { echo "Parameter YAML not found: $PARAMS" >&2; exit 2; }
LOG_DIR="${2:-/tmp/nvwa_br_tensorrt_bench_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$LOG_DIR"
LOG_DIR="$(realpath "$LOG_DIR")"
command -v ros2 >/dev/null
command -v nvidia-smi >/dev/null
command -v timeout >/dev/null
echo "Logs: $LOG_DIR"
echo "GPU lock: ${NVWA_GPU_LOCK_PATH:-/tmp/nvwa_gpu0.inference.lock}"
echo "All five engines are loaded together; binding smoke tests run through the shared GPU gate."
nvidia-smi --query-gpu=timestamp,index,name,memory.total,memory.used,utilization.gpu,power.draw --format=csv -lms 200 >"$LOG_DIR/nvidia-smi.csv" 2>&1 &
MONITOR_PID=$!
LAUNCH_PID=""
cleanup(){
  if [[ -n "$LAUNCH_PID" ]] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
    kill -TERM "$LAUNCH_PID" 2>/dev/null || true
    wait "$LAUNCH_PID" 2>/dev/null || true
  fi
  kill -TERM "$MONITOR_PID" 2>/dev/null || true
  wait "$MONITOR_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM
timeout 180s ros2 launch nvwa_br_tensorrt br_tensorrt_vision_stack.launch.py \
  params_file:="$PARAMS" mode:=ALL check_model_only:=true enable_router:=false \
  enable_pose:=true enable_seg:=true enable_led:=true enable_logo:=true enable_mustika:=true \
  >"$LOG_DIR/launch.log" 2>&1 &
LAUNCH_PID=$!
set +e
wait "$LAUNCH_PID"
STATUS=$?
set -e
LAUNCH_PID=""
kill -TERM "$MONITOR_PID" 2>/dev/null || true
wait "$MONITOR_PID" 2>/dev/null || true
trap - EXIT INT TERM
for model in pose led logo mustika; do
  if ! grep -Fq "MODEL_CHECK_PASS model=$model" "$LOG_DIR/launch.log"; then
    echo "MISSING_MODEL_CHECK: $model (inspect $LOG_DIR/launch.log)" >&2
    STATUS=1
  fi
done
if ! grep -Fq "SEG_BINDING_SMOKE_PASS" "$LOG_DIR/launch.log"; then
  echo "MISSING_MODEL_CHECK: seg (inspect $LOG_DIR/launch.log)" >&2
  STATUS=1
fi
if [[ -s "$LOG_DIR/nvidia-smi.csv" ]]; then
  PEAK="$(awk -F, 'NR>1 {v=$5; gsub(/[^0-9.]/,"",v); if(v+0>m)m=v+0} END{if(m)printf "%.0f",m;else print "unknown"}' "$LOG_DIR/nvidia-smi.csv")"
  echo "PEAK_GPU_MEMORY_MIB=$PEAK"
fi
echo "LAUNCH_EXIT_CODE=$STATUS"
echo "Review launch.log and nvidia-smi.csv. This is a binding/resource smoke test, not an accuracy benchmark."
exit "$STATUS"
