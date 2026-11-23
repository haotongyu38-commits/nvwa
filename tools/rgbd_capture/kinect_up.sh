#!/usr/bin/env bash
# ============================================================================
# 起 Azure Kinect 驱动（采集前跑这个，另开一个终端再跑 ./capture.sh）
#
#     ./kinect_up.sh              # 720P @ 15 fps，采集用推荐档
#     ./kinect_up.sh --check      # 只体检：已有驱动？设备在不在？话题出图没？
#     ./kinect_up.sh --force      # 已有驱动时强行再起一个（**基本不该用**）
#     ./kinect_up.sh --fps 5      # 相机稳不住 15 fps 时降档
#
# 为什么把参数写死在这个脚本里
# ---------------------------
# 1) point_cloud 与 rgb_point_cloud **必须同时 false**。只关一个会让 SDK 直接
#    拒绝设备配置（日志里是 Incompatible options / Failed to generate a device
#    configuration），表现却是"驱动进程活着但永远没有图"，很容易误判成 USB 故障。
# 2) WFOV_UNBINNED 只支持 5 / 15 fps，给 30 会直接失败；要 30 fps 得换 NFOV_UNBINNED。
# 3) 采集只用 /rgb/image_raw + /depth_to_rgb/image_raw + 两个 camera_info，
#    点云和 IR 没人用，开着只是白烧 USB 带宽。
# 4) **同一时刻只允许一个驱动进程。** 两个进程抢同一个 USB 设备时，SDK 不会
#    报"设备忙"，而是拿到 nil capture，每隔 30ms 打一行
#        Invalid k4a_capture_t (nil) / Invalid argument to capture_get_color_image()
#    两个进程**都**出不了图，最后 node 直接 core dump（terminate called without
#    an active exception）。看起来特别像"相机或 USB 坏了"，实际只是起了两个。
#    所以本脚本启动前会检测已有驱动并拒绝，确需强上时加 --force。
# ============================================================================
set -uo pipefail

FPS=15
RES=720P
DEPTH_MODE=WFOV_UNBINNED
CHECK_ONLY=0
FORCE=0

while [ $# -gt 0 ]; do
  case "$1" in
    --fps)        FPS="${2:?}"; shift ;;
    --res)        RES="${2:?}"; shift ;;
    --depth-mode) DEPTH_MODE="${2:?}"; shift ;;
    --check)      CHECK_ONLY=1 ;;
    --force)      FORCE=1 ;;
    -h|--help)    sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "未知参数：$1" >&2; exit 2 ;;
  esac
  shift
done

set +u
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
for ws in "${NVWA_K4A_WS:-}" /data/RGBD/azure_kinect_ws "$HOME/azure_kinect_ws"; do
  if [ -n "$ws" ] && [ -f "$ws/install/setup.bash" ]; then
    source "$ws/install/setup.bash"
    K4A_WS="$ws"
    break
  fi
done
set -u

if ! ros2 pkg prefix azure_kinect_ros_driver >/dev/null 2>&1; then
  echo "[FATAL] 找不到 azure_kinect_ros_driver 包。" >&2
  echo "        设 NVWA_K4A_WS 指向驱动工作空间，例如：" >&2
  echo "        NVWA_K4A_WS=/data/RGBD/azure_kinect_ws ./kinect_up.sh" >&2
  exit 3
fi
echo "[信息] 驱动工作空间：${K4A_WS:-（已在环境里）}"

if lsusb 2>/dev/null | grep -qi "045e:097"; then
  echo "[信息] USB 上找到 Azure Kinect"
else
  echo "[警告] USB 上没看到 045e:097x 设备：检查线、口（必须 USB3）、供电" >&2
fi

# ---- 已有驱动检测：两个驱动抢设备会让双方都拿 nil capture ----
DRIVER_PATTERN="azure_kinect_ros_driver/lib/azure_kinect_ros_driver/node"
existing_driver() {
  pgrep -af "$DRIVER_PATTERN" 2>/dev/null \
    | grep -v 'pgrep -af' \
    | grep -v "^ *$$ " \
    | grep -v "^ *$PPID " \
    | head -5
}

if [ "$CHECK_ONLY" -eq 1 ]; then
  ds=$(existing_driver || true)
  if [ -n "$ds" ]; then
    echo "[体检] 已有驱动在跑（PID 与命令行）："
    echo "$ds" | sed 's/^/    /'
    echo "    ⚠ 只允许一个驱动。若这里有你不知道的进程，先停掉再起。"
  else
    echo "[体检] 没有驱动在跑"
  fi
  echo "[体检] 当前图像话题："
  ros2 topic list 2>/dev/null | grep -E "^/(rgb|depth_to_rgb)/" || echo "  （没有）"
  exit 0
fi

ds=$(existing_driver || true)
if [ -n "$ds" ] && [ "$FORCE" -ne 1 ]; then
  echo "[FATAL] 已有一个 Kinect 驱动在跑，拒绝重复启动：" >&2
  echo "$ds" | sed 's/^/        /' >&2
  echo "        两个驱动会抢同一个 USB 设备，SDK 拿到 nil capture，" >&2
  echo "        结果是**两个都出不了图**并可能 core dump。" >&2
  echo "        要么直接用已经在跑的那个，要么先停掉它；确需强上：--force" >&2
  exit 4
fi

echo "[信息] 启动驱动：${RES} @ ${FPS} fps，depth_mode=${DEPTH_MODE}，不生成点云"
echo "[信息] 出图后在另一个终端跑：./capture.sh --session <名字> --prefix <前缀>"
exec ros2 launch azure_kinect_ros_driver driver.launch.py \
  color_resolution:="$RES" fps:="$FPS" depth_mode:="$DEPTH_MODE" \
  point_cloud:=false rgb_point_cloud:=false
