#!/usr/bin/env bash
# 只构建 TR（取塔机器人）相关包：伺服 / LOGO 位姿 / 五色石。
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
# shellcheck disable=SC1091
source /opt/ros/humble/setup.sh

colcon build --symlink-install \
  --packages-up-to nvwa_tr_servo meic_logo_pnp nvwa_tr_stone "$@"
