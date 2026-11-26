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

# 定位能力边界（A53）。这些是"能力不许被偷偷放宽"的守卫：
#   test_registration_boundary  - 没证据不许报可信，且不许有人工开关
#   test_relative_pose_boundary - B 的相对位姿不得混进定位链
#   test_prior_map              - 先验图必须有可追溯来源，示例图一律拒绝
#   test_acceptance_metrics     - 验收指标算法正确，且没跑的不会被说成通过
echo "== 定位边界与验收（pytest） =="
python3 -m pytest tests/localization tests/layering -q

# 先验图登记表自检（当前为空 = 没有可用赛场图，这是真实状态）。
echo "== 先验图登记 =="
python3 scripts/check_prior_map.py --list

# install 目标自检：本地有、仓库没有的路径会让 CI 干净检出失败。
echo "== install 目标自检 =="
python3 scripts/check_install_dirs.py

# 厂商预编译库：SHA256 与记录比对，防止二进制被静默替换。
echo "== Livox SDK 入库校验 =="
python3 scripts/check_livox_sdk.py

# 验收框架自检：只检查软件侧前置条件，不产生任何实车结论。
echo "== 验收框架前置条件 =="
python3 scripts/localization_acceptance.py --check
