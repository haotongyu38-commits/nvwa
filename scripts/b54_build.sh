#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
if [[ -r install/setup.bash ]]; then source install/setup.bash; fi
colcon build --symlink-install --packages-up-to nvwa_br_tensorrt --cmake-args -DNVWA_BUILD_TENSORRT=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
