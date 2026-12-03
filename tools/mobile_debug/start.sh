#!/usr/bin/env bash
set -Eeuo pipefail
tool_dir="$(cd -- "$(dirname -- "$0")" && pwd)"
repo="${1:-}"
if [[ -z "$repo" || ! -f "$repo/scripts/b54_all_vision.sh" ]]; then
  echo '用法：bash start.sh /data/workspace/nvwa_b56 [--profile b56-three|b56-all|b54-all] [--port 8765]'
  exit 2
fi
repo="$(realpath "$repo")"
shift
set +u
source /opt/ros/humble/setup.bash
if [[ -n "${B56_DRIVER_SETUP:-}" ]]; then source "$B56_DRIVER_SETUP"; fi
if [[ -f "$repo/install/local_setup.bash" ]]; then source "$repo/install/local_setup.bash"; fi
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-21}"
if [[ ! -x "$tool_dir/.venv/bin/python" ]]; then
  /usr/bin/python3 -m venv --system-site-packages "$tool_dir/.venv"
fi
if ! "$tool_dir/.venv/bin/python" -c 'import aiohttp' >/dev/null 2>&1; then
  "$tool_dir/.venv/bin/python" -m pip install -r "$tool_dir/requirements.txt"
fi
exec "$tool_dir/.venv/bin/python" "$tool_dir/server.py" --repo "$repo" "$@"
