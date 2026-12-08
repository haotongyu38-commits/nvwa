#!/usr/bin/env bash
# Dedicated offline BR perception benchmark. No robot or actuator launch.
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ "${1:-}" == build ]]; then
  exec bash scripts/b123.sh build
fi
source /opt/ros/humble/setup.bash
if [[ -n "${B56_DRIVER_SETUP:-}" ]]; then source "$B56_DRIVER_SETUP"; fi
if [[ "${1:-}" == replay ]]; then
  [[ -r install/local_setup.bash ]] || { echo "Build with scripts/b128_replay.sh build first" >&2; exit 2; }
  source install/local_setup.bash
fi
exec /usr/bin/python3 scripts/b128_replay.py "$@"
