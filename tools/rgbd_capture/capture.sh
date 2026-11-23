#!/usr/bin/env bash
# ============================================================================
# NVWA R8 采集入口 —— 一条命令起采集，不用自己 source 环境
#
#     ./capture.sh --session RR_aligned_001 --prefix rr_ --interval 0.2 --count 120
#
# 它做三件事：
#   1. source ROS 2（自动找 /opt/ros/*，可用 ROS_DISTRO 指定）
#   2. source Azure Kinect 驱动工作空间（只为了能连上驱动话题，不启动相机）
#   3. 跑 capture_rgbd.py，参数原样透传
#
# 相机驱动需要**另外**跑起来（本脚本不启动相机）：
#     ros2 launch azure_kinect_ros_driver driver.launch.py \
#         color_resolution:=720P fps:=15 depth_mode:=WFOV_UNBINNED \
#         point_cloud:=false rgb_point_cloud:=false
#
# 环境变量（一般不用设）：
#     NVWA_K4A_WS   驱动工作空间路径，默认自动搜 /data/RGBD/azure_kinect_ws 等
#     ROS_DISTRO    默认 humble
# ============================================================================
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPT="$HERE/capture_rgbd.py"

if [ ! -f "$SCRIPT" ]; then
  echo "[FATAL] 找不到 $SCRIPT" >&2
  exit 1
fi

# ---- 1. ROS 2 ----
if [ -z "${ROS_DISTRO:-}" ]; then
  if [ -f /opt/ros/humble/setup.bash ]; then
    ROS_DISTRO=humble
  else
    ROS_DISTRO="$(ls /opt/ros 2>/dev/null | head -1)"
  fi
fi
# ROS 的 setup.bash 会读写未定义变量，与本脚本的 set -u 冲突（典型报错：
# "AMENT_TRACE_SETUP_FILES: 未绑定的变量"），所以 source 期间临时关掉 nounset。
if [ -n "${ROS_DISTRO:-}" ] && [ -f "/opt/ros/$ROS_DISTRO/setup.bash" ]; then
  set +u
  # shellcheck disable=SC1090
  source "/opt/ros/$ROS_DISTRO/setup.bash"
  set -u
else
  echo "[警告] 没找到 /opt/ros/*/setup.bash，若 rclpy 导入失败请手动 source" >&2
fi

# ---- 2. Azure Kinect 驱动工作空间 ----
if [ -n "${NVWA_K4A_WS:-}" ]; then
  CANDIDATES=("$NVWA_K4A_WS")
else
  CANDIDATES=(
    /data/RGBD/azure_kinect_ws
    "$HOME/azure_kinect_ws"
    "$HOME/dev/azure_kinect_ws"
    /opt/azure_kinect_ws
    "$HERE/../../../RGBD/azure_kinect_ws"
  )
fi
for ws in "${CANDIDATES[@]}"; do
  if [ -f "$ws/install/setup.bash" ]; then
    set +u
    # shellcheck disable=SC1090
    source "$ws/install/setup.bash"
    set -u
    K4A_FOUND=1
    break
  fi
done
if [ -z "${K4A_FOUND:-}" ]; then
  echo "[提示] 没找到 Azure Kinect 驱动工作空间（不影响采集，只影响 ros2 bag 话题解析）" >&2
fi

# ---- 3. 跑采集 ----
exec python3 "$SCRIPT" "$@"
