#!/usr/bin/env bash
set -Eeuo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
for f in scripts/*.sh; do bash -n "$f"; done
python3 -m py_compile scripts/c_joint*.py
python3 -m pytest tests/layering tests/localization -q
bash scripts/test_fast_core.sh
bash scripts/test_fast_geometry.sh
if [[ "${1:-}" == --ros ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  set -u
  colcon test --packages-select nvwa_common nvwa_br_tensorrt point_lio_adapter nvwa_localization_health --event-handlers console_direct+
  colcon test-result --verbose
fi
