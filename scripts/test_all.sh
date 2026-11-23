#!/usr/bin/env bash
# 全量测试：C++（colcon test）+ Python（pytest）+ 规则/类别镜像漂移检测。
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
# shellcheck disable=SC1091
source /opt/ros/humble/setup.sh

status=0

echo "== C++ 测试 =="
colcon test "$@" || status=1
colcon test-result --all --verbose | tail -5 || status=1

echo
echo "== Python 测试 =="
python3 -m pytest -q || status=1

echo
echo "== 纯算法层（普通 CMake 包；colcon 不会收集它们的 ctest 结果，必须单独跑）=="
for pkg in nvwa_tracking nvwa_event_manager nvwa_change_detector; do
  if [[ -d "build/${pkg}" ]]; then
    ctest --test-dir "build/${pkg}" --output-on-failure || status=1
  else
    echo "  ${pkg}：未构建（先跑 make build）"
    status=1
  fi
done

echo
echo "== 规则/类别镜像漂移 =="
python3 field/generators/gen_rules.py --check || status=1
python3 field/generators/gen_tower_classes.py --check || status=1

exit "${status}"
