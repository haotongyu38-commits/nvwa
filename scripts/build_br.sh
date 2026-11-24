#!/usr/bin/env bash
# 只构建 BR（补天机器人）相关包：感知 / 世界 / 任务 / 导航 / 启动。
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
# shellcheck disable=SC1091
source /opt/ros/humble/setup.sh

colcon build --symlink-install \
  --packages-up-to nvwa_br_bringup nvwa_br_detector nvwa_br_mission_runner \
  nvwa_br_perception_core "$@"
