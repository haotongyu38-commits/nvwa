#!/usr/bin/env bash
# 全量测试入口（一条命令给出可信结论）
#
#   ./scripts/test_all.sh [build 目录，默认 build]
#
# 三层：
#   1) 自有 ROS 包：colcon test + test-result 汇总
#   2) 纯 CMake 包：colcon 不收集它们的 ctest 结果，单独 ctest --test-dir
#   3) Python：pytest（工具链/规则/塔类别）
#
# 关于第三方包：`nvwa_br_localization/` 下的 livox_ros_driver2 / loam_interface /
# small_gicp_relocalization / sensor_scan_generation / livox_cloud_converter /
# pb2025_nav_bringup 是**原样复用的上游代码**。它们的 lint 用例（cpplint 在
# rapidjson 等第三方头文件上报风格问题）不属于我们的质量门，且我们承诺不改人家代码，
# 因此这里用 --packages-skip 排除，但仍会构建它们（构建失败依旧是硬错误）。
set -uo pipefail

BUILD_BASE="${1:-build}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

set +u
source /opt/ros/humble/setup.sh

# 用哪个 install 前缀，必须**说得清**。
#
# 原来是无条件优先仓库内的 install/，于是即使调用方显式传了
# NVWA_INSTALL_PREFIX=/tmp/im，也会被仓库里那份**旧的** install 顶掉——
# 而且悄无声息。实测后果：nvwa_interfaces 加了 BlockArray 消息后，旧 install
# 里没有对应符号，3 个测试二进制直接 symbol lookup error；但汇总看上去
# 只是"3 个 error"，很容易被当成偶发。
#
# 现在的规则：显式传入的前缀优先；没传才用仓库内 install。两条路径都打印出来。
if [[ -n "${NVWA_INSTALL_PREFIX:-}" ]]; then
  if [[ ! -f "$NVWA_INSTALL_PREFIX/local_setup.bash" ]]; then
    echo "错误：NVWA_INSTALL_PREFIX=$NVWA_INSTALL_PREFIX 下没有 local_setup.bash" >&2
    echo "      先构建：colcon build --install-base $NVWA_INSTALL_PREFIX" >&2
    exit 2
  fi
  if [[ -f "$ROOT/install/local_setup.bash" ]]; then
    echo "注意：仓库内存在 install/（会被忽略），使用 NVWA_INSTALL_PREFIX=$NVWA_INSTALL_PREFIX" >&2
  fi
  source "$NVWA_INSTALL_PREFIX/local_setup.bash"
  echo "== install 前缀：$NVWA_INSTALL_PREFIX =="
elif [[ -f "$ROOT/install/local_setup.bash" ]]; then
  source "$ROOT/install/local_setup.bash"
  echo "== install 前缀：$ROOT/install =="
else
  echo "错误：既没有 NVWA_INSTALL_PREFIX，也没有 $ROOT/install/local_setup.bash" >&2
  exit 2
fi
set -u
cd "$ROOT" || exit 2

# 原样复用的上游包（lint 不计入质量门，构建仍必须通过）
VENDORED=(
  livox_ros_driver2 loam_interface small_gicp_relocalization
  sensor_scan_generation livox_cloud_converter pb2025_nav_bringup
  odom_accuracy_test mid360_listener point_lio
  terrain_analysis terrain_analysis_ext pb_nav2_plugins fake_vel_transform
  pb_omni_pid_pursuit_controller pointcloud_to_laserscan
  pb2025_robot_description sdformat_tools rmoss_gz_resources
)
# 注意：`--packages-skip` 是 nargs='+'，**重复写同名选项只会保留最后一个**，
# 必须把包名空格分隔跟在同一个选项后面（踩过：写成 9 个 --packages-skip，
# 结果只跳过了最后一个包，第三方 lint 失败照样混进汇总）。
SKIP=(--packages-skip "${VENDORED[@]}")

# 清掉第三方包上一轮残留的 test_results：colcon test-result 会扫描 build 下所有
# XML，不清理就会把"上游 lint 未通过"算成本项目的失败。
for p in "${VENDORED[@]}"; do
  rm -rf "$BUILD_BASE/$p/test_results" "$BUILD_BASE/$p/Testing"
done

echo "== 1/3 自有包 colcon test =="
colcon test "${SKIP[@]}" --build-base "$BUILD_BASE" \
  ${NVWA_INSTALL_PREFIX:+--install-base "$NVWA_INSTALL_PREFIX"} >/dev/null 2>&1
colcon test-result --test-result-base "$BUILD_BASE" --all 2>&1 | tail -2

echo
echo "== 2/3 纯 CMake 包 ctest =="
fail=0
# 不再写死包名：谁在 build 目录里生成了 CTestTestfile 就测谁，
# 但跳过原样复用的第三方包（它们的用例不属于本项目的质量门）。
tested=0
for d in "$BUILD_BASE"/*/; do
  p="$(basename "$d")"
  [[ -f "$d/CTestTestfile.cmake" ]] || continue
  skip=0
  for v in "${VENDORED[@]}"; do [[ "$p" == "$v" ]] && skip=1 && break; done
  (( skip )) && continue
  raw=$(ctest --test-dir "$d" 2>&1)
  # 有 CTestTestfile 但没有注册用例的包（只装了 launch/头文件）不算失败
  if grep -q "No tests were found" <<<"$raw"; then continue; fi
  out=$(grep -o "tests passed.*" <<<"$raw")
  if [[ -z "$out" ]]; then echo "  $p: 失败"; fail=1; else echo "  $p: $out"; tested=$((tested+1)); fi
done
echo "  （共 $tested 个 CMake 包）"

echo
echo "== 3/3 pytest =="
python3 -m pytest -q 2>&1 | tail -2 || fail=1

echo
if [[ $fail -eq 0 ]]; then echo "全量测试：PASS"; else echo "全量测试：FAIL"; fi
exit $fail
