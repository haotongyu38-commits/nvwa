#!/usr/bin/env bash
# 远端协作包的 Python 回归（纯 Python，不需要 ROS 环境）。
# 注意：这些模块现在位于 python/nvwa_common/（原 nvwa_common/ 让给工作书要求的 C++ 库），
# 因此这里显式把 python/ 加进 PYTHONPATH，保证 `from nvwa_common.x import y` 仍可解析。
set -euo pipefail
cd "$(dirname "$0")/.."
PYTHONPATH="python${PYTHONPATH:+:$PYTHONPATH}" python3 -m unittest discover -s tests -p 'test_*.py' -v

# 场地先验：结构/数值非法直接失败；只是"没填全"则放行（状态会是 UNKNOWN）。
# 发车前请改用 --strict。
echo "== 场地先验校验 =="
python3 field/generators/gen_field_prior.py --check
python3 field/generators/validate_field.py

# 依赖声明：CMakeLists 里 find_package 了工作区内的包，package.xml 就必须声明。
# 不声明的话 colcon 排不出正确顺序，**干净构建会失败**（本地能过只是因为
# install 目录里早就有那个包了）。见脚本头部说明。
echo "== 依赖声明校验 =="
python3 scripts/check_package_deps.py
