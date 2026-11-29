#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
case "${1:-}" in
tr) export ROS_DOMAIN_ID=22; node=tr_optical_sender;;
br) export ROS_DOMAIN_ID=21; node=br_optical_receiver;;
*) echo "usage: bash scripts/optical_tag.sh tr|br" >&2; exit 2;;
esac
exec ros2 run nvwa_optical_tag "$node" --ros-args --params-file nvwa_optical_tag/config/optical.yaml
