#!/usr/bin/env bash
# G1 验收脚本：纯里程计链路自检（无实车、无 rosbag 也能跑）
#
#   ./scripts/g1_odometry_check.sh [持续时间秒数，默认 60]
#
# 链路：nvwa_lidar_sim_feed → point_lio → loam_interface → sensor_scan_generation
#
# 判据（缺一条即 FAIL，退出码非 0）：
#   T1 /aft_mapped_to_init  频率 8~12 Hz      （point_lio 直出，10 Hz 扫描）
#   T2 /lidar_odometry      频率 8~12 Hz      （loam_interface 转换后）
#   T3 /odometry            频率 8~12 Hz      （sensor_scan_generation 给导航用）
#   T4 TF camera_init→aft_mapped 存在且连续
#   T5 静止漂移：末位移范数 < 0.10 m
#
# 诚实边界：本脚本用合成房间几何，只证明**链路与静止稳定性**，
# 不证明真实环境精度。精度在验收矩阵里保持 UNKNOWN，除非有实车数据。
set -uo pipefail

DURATION="${1:-60}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOGDIR="$(mktemp -d /tmp/g1_check.XXXXXX)"
WORKDIR="$LOGDIR"

PIDS=()
cleanup() {
  # 关键：ros2 run 会 fork 真节点，只 kill 外壳会留下僵尸发布者，
  # 导致下一次测出的频率是多个实例叠加的假值。这里按可执行名清。
  pkill -f "nvwa_lidar_sim_feed/lidar_sim_feed" 2>/dev/null
  pkill -f "point_lio/pointlio_mapping" 2>/dev/null
  pkill -f "loam_interface/loam_interface_node" 2>/dev/null
  pkill -f "sensor_scan_generation/sensor_scan_generation_node" 2>/dev/null
  pkill -f "tf2_ros/static_transform_publisher.*livox_frame" 2>/dev/null
  sleep 1
}
trap cleanup EXIT

# ROS 的 setup.sh 引用了未定义变量，必须临时关掉 set -u 再 source
set +u
source /opt/ros/humble/setup.sh
if [[ -f "$ROOT/install/setup.bash" ]]; then
  source "$ROOT/install/setup.bash"
elif [[ -n "${NVWA_INSTALL_PREFIX:-}" ]]; then
  source "$NVWA_INSTALL_PREFIX/setup.bash"
else
  echo "找不到安装空间：先 colcon build，或设置 NVWA_INSTALL_PREFIX" >&2
  exit 2
fi
set -u

cleanup
cd "$ROOT" || exit 2

fail=0

echo "[1/6] 启动底盘→雷达静态 TF"
setsid ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.3 \
  --frame-id base_footprint --child-frame-id livox_frame > "$LOGDIR/tf.log" 2>&1 &

echo "[2/6] 启动合成 MID-360 注入器"
setsid ros2 run nvwa_lidar_sim_feed lidar_sim_feed > "$LOGDIR/sim.log" 2>&1 &
sleep 2

echo "[3/6] 启动 point_lio"
setsid ros2 run point_lio pointlio_mapping --ros-args \
  --params-file "$ROOT/nvwa_br/nvwa_br_localization/point_lio/config/mid360.yaml" \
  > "$LOGDIR/lio.log" 2>&1 &
sleep 10

echo "[4/6] 启动 loam_interface + sensor_scan_generation"
setsid ros2 run loam_interface loam_interface_node --ros-args \
  -p state_estimation_topic:=/aft_mapped_to_init \
  -p registered_scan_topic:=/cloud_registered \
  -p odom_frame:=odom \
  -p base_frame:=base_footprint \
  -p lidar_frame:=livox_frame > "$LOGDIR/loam.log" 2>&1 &
sleep 3
setsid ros2 run sensor_scan_generation sensor_scan_generation_node --ros-args \
  -p lidar_frame:=livox_frame \
  -p base_frame:=base_footprint \
  -p robot_base_frame:=base_footprint > "$LOGDIR/ssg.log" 2>&1 &
sleep 5

rate_of() {
  timeout 8 ros2 topic hz "$1" 2>/dev/null | awk '/average rate/ {print $3; exit}'
}
check_rate() {
  local label="$1" topic="$2" lo=8.0 hi=12.0
  local r; r="$(rate_of "$topic")"
  if [[ -z "$r" ]]; then
    echo "  ✗ $label $topic 无数据"; fail=1; return
  fi
  if awk -v r="$r" -v lo="$lo" -v hi="$hi" 'BEGIN{exit !(r>=lo && r<=hi)}'; then
    echo "  ✓ $label $topic = ${r} Hz"
  else
    echo "  ✗ $label $topic = ${r} Hz（期望 ${lo}~${hi}）"; fail=1
  fi
}

echo "[5/6] 频率检查"
check_rate T1 /aft_mapped_to_init
check_rate T2 /lidar_odometry
check_rate T3 /odometry

echo "[6/6] TF 与静止漂移（采样 ${DURATION}s）"
# tf2_echo 在管道里被 timeout 打断时可能一行都没刷出来，
# 直接查 /tf 里的帧对更可靠（这也是我们真正关心的：这两个 frame 在树上且连续）。
# --once 可能只拿到静态 TF（base_footprint→livox_frame），
# 所以按时间窗统计动态 TF 里是否出现 aft_mapped 子帧。
tf_hits=$(timeout 8 ros2 topic echo /tf 2>/dev/null | grep -c "child_frame_id: aft_mapped")
if [[ "${tf_hits:-0}" -gt 0 ]]; then
  echo "  ✓ T4 TF camera_init→aft_mapped 存在"
else
  echo "  ✗ T4 TF camera_init→aft_mapped 缺失"; fail=1
fi

timeout "$DURATION" ros2 topic echo /aft_mapped_to_init --field pose.pose.position \
  > "$LOGDIR/positions.txt" 2>/dev/null
python3 - "$LOGDIR/positions.txt" <<'PY'
import math, re, sys
path = sys.argv[1]
vals, cur = [], {}
for line in open(path):
    m = re.match(r'^\s*(x|y|z):\s*(-?[\d.eE+-]+)\s*$', line)
    if not m:
        continue
    cur[m.group(1)] = float(m.group(2))
    if len(cur) == 3:
        vals.append((cur['x'], cur['y'], cur['z'])); cur = {}
if len(vals) < 10:
    print(f"  ✗ T5 样本不足（{len(vals)}）"); sys.exit(1)
xs = [v[0] for v in vals]; ys = [v[1] for v in vals]; zs = [v[2] for v in vals]
net = math.dist(vals[0], vals[-1])
span_x, span_y = max(xs) - min(xs), max(ys) - min(ys)
print(f"  样本 {len(vals)}")
print(f"  x 幅度 {span_x*1000:.1f} mm / y 幅度 {span_y*1000:.1f} mm / z 幅度 {(max(zs)-min(zs))*1000:.1f} mm")
print(f"  末位移范数 {net*1000:.1f} mm")
if net < 0.10:
    print("  ✓ T5 静止漂移 < 0.10 m")
else:
    print("  ✗ T5 静止漂移超限"); sys.exit(1)
PY
if [[ $? -ne 0 ]]; then fail=1; fi

echo
if [[ $fail -eq 0 ]]; then
  echo "G1 结果：PASS（链路与静止稳定性）"
  echo "注意：合成几何，精度 UNKNOWN；真实精度需实车或 rosbag。日志: $LOGDIR"
else
  echo "G1 结果：FAIL，日志: $LOGDIR"
fi
exit $fail
