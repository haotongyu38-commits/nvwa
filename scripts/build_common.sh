#!/usr/bin/env bash
# 构建全部包（含纯算法层与 ROS 适配层）。
# 纯算法层的分层约束由 tests/layering/test_no_ros_in_pure_libs.py 守护，不靠人自觉。
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

# ROS 2 环境（本机为 Humble）。不用 setup.bash：在非交互 shell 下它会静默不生效。
# shellcheck disable=SC1091
source /opt/ros/humble/setup.sh

colcon build --symlink-install "$@"
