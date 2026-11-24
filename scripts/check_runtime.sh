#!/usr/bin/env bash
# 现场自检：环境、相机、TF、节点。只读取，不改配置。
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
# shellcheck disable=SC1091
source /opt/ros/humble/setup.sh

echo "== 1. 关键依赖 =="
for pkg in rclcpp tf2_ros cv_bridge sensor_msgs nav2_msgs; do
  if ros2 pkg prefix "${pkg}" >/dev/null 2>&1; then
    echo "  OK   ${pkg}"
  else
    echo "  MISS ${pkg}（现场会缺功能，务必先装）"
  fi
done

echo
echo "== 2. 相机话题（RGB-D 是否存在） =="
ros2 topic list 2>/dev/null | grep -E 'image_raw|depth|points|camera_info' || echo "  没有发现相机话题"

echo
echo "== 3. TF 关键帧 =="
ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | head -5 || echo "  tf2_echo 不可用"

echo
echo "== 4. 本项目节点 =="
ros2 node list 2>/dev/null | grep -E 'nvwa|logo|servo' || echo "  未发现本项目节点"
