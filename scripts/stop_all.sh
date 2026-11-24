#!/usr/bin/env bash
set -Eeuo pipefail
ROLE="${1:-}"
case "$ROLE" in
  br|tr)
    if systemctl --user --quiet is-active "nvwa-$ROLE.service";then
      systemctl --user stop "nvwa-$ROLE.service"
    else
      echo "nvwa-$ROLE.service is not active; stop manually launched terminal with Ctrl+C"
    fi
    ;;
  *) echo "Usage: $0 br|tr (only stops NVWA user service, never other ROS processes)" >&2;exit 2;;
esac
