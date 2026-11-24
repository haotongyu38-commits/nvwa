#!/usr/bin/env bash
set -Eeuo pipefail
NVWA_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
export NVWA_ROOT
load_ros(){
  if [[ ! -f /opt/ros/humble/setup.bash ]];then echo "ROS 2 Humble not installed" >&2;return 1;fi
  # shellcheck disable=SC1091
  set +u;source /opt/ros/humble/setup.bash;set -u
  if [[ ! -f "$NVWA_ROOT/install/setup.bash" ]];then
    echo "Missing install/setup.bash; first run scripts/build.sh" >&2;return 1
  fi
  set +u;source "$NVWA_ROOT/install/setup.bash";set -u
}
load_env(){
  local f="$1"
  if [[ -f "$f" ]];then set -a;source "$f";set +a;fi
}
