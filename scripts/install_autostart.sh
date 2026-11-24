#!/usr/bin/env bash
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$HERE/common.sh"
ROLE="${1:-}"
ACTION="${2:-install}"
[[ "$ROLE" == br || "$ROLE" == tr ]] ||
  { echo "Usage: $0 br|tr [install|enable|disable|status]" >&2;exit 2; }
[[ "$ACTION" == install || "$ACTION" == enable || "$ACTION" == disable || "$ACTION" == status ]] ||
  { echo "Unsupported action: $ACTION" >&2;exit 2; }
DEST="$HOME/.config/systemd/user/nvwa-$ROLE.service"
if [[ "$ACTION" == install || "$ACTION" == enable ]];then
  mkdir -p "$(dirname "$DEST")"
  sed "s|@NVWA_ROOT@|$NVWA_ROOT|g" "$NVWA_ROOT/deployment/systemd/nvwa-$ROLE.service.in" > "$DEST"
  systemctl --user daemon-reload
  echo "Installed: $DEST (NO service started yet)"
fi
case "$ACTION" in
  enable)
    systemctl --user enable "nvwa-$ROLE.service"
    echo "Enabled for user session. For boot without login, administrator must configure loginctl enable-linger."
    ;;
  disable) systemctl --user disable --now "nvwa-$ROLE.service";;
  status) systemctl --user --no-pager status "nvwa-$ROLE.service" || true;;
esac
