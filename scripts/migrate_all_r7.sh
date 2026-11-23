#!/usr/bin/env bash
# 一条命令完成 R7 -> nvwa 的整包迁移（可重复执行，幂等）。
#
#   ./scripts/migrate_all_r7.sh          # 真正复制
#   ./scripts/migrate_all_r7.sh --dry-run
#
# 铁律：源仓库 /data/workspace/nvwa_vision **只读**；本脚本只往当前工作区写。
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

DRY_RUN=""
if [[ "${1:-}" == "--dry-run" ]]; then
  DRY_RUN="--dry-run"
fi

# src_rel -> dest_rel   （映射依据：工作书第四节的目录结构 + docs/migration/migration_manifest.yaml）
MAPPINGS=(
  "common/meic_vision_common|nvwa_common/nvwa_facts"
  "custom/interfaces/meic_vision_msgs|nvwa_common/nvwa_interfaces"
  "custom/perception/meic_vision_core|nvwa_br/nvwa_br_perception/nvwa_br_perception_core"
  "custom/perception/meic_vision_detector|nvwa_br/nvwa_br_perception/nvwa_br_detector"
  "custom/perception/meic_vision_devtools|tools/diagnostics/nvwa_devtools"
  "action/bringup/meic_vision_bringup|nvwa_br/nvwa_br_bringup"
  "custom/control/meic_vision_servo|nvwa_tr/nvwa_tr_perception/nvwa_tr_servo"
  "custom/perception/meic_logo_pnp|nvwa_tr/nvwa_tr_perception/meic_logo_pnp"
  "custom/perception/meic_vision_stone|nvwa_tr/nvwa_tr_perception/nvwa_tr_stone"
  "custom/mission/nuwa_mission_runner|nvwa_br/nvwa_br_mission/nvwa_br_mission_runner"
)

for entry in "${MAPPINGS[@]}"; do
  src="${entry%%|*}"
  dest="${entry##*|}"
  python3 scripts/migrate_r7_package.py "$src" "$dest" $DRY_RUN
done

if [[ -z "$DRY_RUN" ]]; then
  python3 scripts/post_migration_fixes.py
fi
