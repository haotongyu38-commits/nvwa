#!/usr/bin/env bash
# 准备好 livox_ros_driver2 需要的 Livox-SDK2 共享库。
#
# 为什么需要这个脚本
# ------------------
# 仓库里的 `.gitignore` 有全局 `*.so` 规则，而 `livox_ros_driver2` 的 CMakeLists
# 硬编码去链接**仓库内**的这一份：
#
#     ${PROJECT_SOURCE_DIR}/Livox-SDK2/lib/amd64/liblivox_lidar_sdk_shared.so
#
# 结果就是：本地机器上碰巧有这份 .so 时能编过，干净检出（CI、新同事的机器）
# 必然链接失败：
#
#     cannot find -llivox_lidar_sdk_shared
#
# 按项目规则不改上游 `livox_ros_driver2` 的 CMakeLists（它是 vendored 上游），
# 所以在这里把**缺失的那一份**补出来：从上游源码构建，再放到它期望的路径。
#
# 安全约定
# --------
# 本脚本**不做任何破坏性删除**。构建目录已存在时：
#   - 不是 Git 仓库    -> 拒绝执行（绝不 rm -rf 一个用户目录）
#   - 是仓库但版本不符  -> 拒绝执行（绝不复用错误版本）
# 想重新构建请自行删除目录，脚本不替你决定。
#
# 用法
# ----
#     bash scripts/setup_livox_sdk.sh              # 缺则构建
#     bash scripts/setup_livox_sdk.sh --check      # 只检查，缺失则非零退出
#
# 环境变量
# --------
#     LIVOX_SDK2_REF   上游 git ref（默认 v1.3.1，固定版本保证可复现）
#     LIVOX_SDK2_SRC   构建目录（默认 /tmp/livox-sdk2）
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VENDOR_DIR="${REPO_ROOT}/nvwa_br/nvwa_br_localization/livox_ros_driver2/Livox-SDK2"
LIVOX_SDK2_REF="${LIVOX_SDK2_REF:-v1.3.1}"
LIVOX_SDK2_SRC="${LIVOX_SDK2_SRC:-/tmp/livox-sdk2}"

CHECK_ONLY=0
if [[ "${1:-}" == "--check" ]]; then
  CHECK_ONLY=1
fi

# 架构 -> 仓库内期望的路径
case "$(uname -m)" in
  x86_64|amd64)  VENDOR_LIB="${VENDOR_DIR}/lib/amd64/liblivox_lidar_sdk_shared.so" ;;
  aarch64|arm64) VENDOR_LIB="${VENDOR_DIR}/lib/arm64/liblivox_lidar_sdk_shared.so" ;;
  *) echo "不支持的架构：$(uname -m)" >&2; exit 1 ;;
esac

if [[ -f "${VENDOR_LIB}" ]]; then
  echo "[livox] 已就绪：${VENDOR_LIB}"
  exit 0
fi

if [[ "${CHECK_ONLY}" == "1" ]]; then
  echo "[livox] 缺失：${VENDOR_LIB}" >&2
  echo "[livox] 运行 bash scripts/setup_livox_sdk.sh 补上" >&2
  exit 1
fi

echo "[livox] 缺失 ${VENDOR_LIB}，开始从上游源码构建（ref=${LIVOX_SDK2_REF}）"

if ! command -v cmake >/dev/null 2>&1; then
  echo "[livox] 需要 cmake" >&2
  exit 1
fi

# ---- 安全前置检查：绝不删除用户目录 ----
if [[ -e "${LIVOX_SDK2_SRC}" && ! -d "${LIVOX_SDK2_SRC}/.git" ]]; then
  echo "[livox] 构建目录已存在但不是 Git 仓库，拒绝删除：${LIVOX_SDK2_SRC}" >&2
  echo "[livox] 请自行确认该目录内容后删除，或设置 LIVOX_SDK2_SRC 指向别处" >&2
  exit 1
fi

if [[ -d "${LIVOX_SDK2_SRC}/.git" ]]; then
  # 已存在则必须是**指定版本**：复用别的版本会得到不可复现的构建结果。
  current_ref="$(git -C "${LIVOX_SDK2_SRC}" describe --tags --exact-match 2>/dev/null \
    || git -C "${LIVOX_SDK2_SRC}" rev-parse --short HEAD 2>/dev/null \
    || echo unknown)"
  if [[ "${current_ref}" != "${LIVOX_SDK2_REF}" ]]; then
    echo "[livox] 构建目录已存在但版本不符：期望 ${LIVOX_SDK2_REF}，实际 ${current_ref}" >&2
    echo "[livox] 拒绝复用。请删除 ${LIVOX_SDK2_SRC} 后重跑，或设置 LIVOX_SDK2_REF 匹配" >&2
    exit 1
  fi
  echo "[livox] 复用已有构建目录（${current_ref}）"
else
  git clone --depth 1 --branch "${LIVOX_SDK2_REF}" \
    https://github.com/Livox-SDK/Livox-SDK2.git "${LIVOX_SDK2_SRC}"
fi

cmake -S "${LIVOX_SDK2_SRC}" -B "${LIVOX_SDK2_SRC}/build" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_STATIC_LIBS=OFF >/dev/null
cmake --build "${LIVOX_SDK2_SRC}/build" -j"$(nproc)" >/dev/null

BUILT_LIB="$(find "${LIVOX_SDK2_SRC}/build" -name 'liblivox_lidar_sdk_shared.so' | head -1)"
if [[ -z "${BUILT_LIB}" ]]; then
  echo "[livox] 构建完成但没找到 liblivox_lidar_sdk_shared.so" >&2
  exit 1
fi

mkdir -p "$(dirname "${VENDOR_LIB}")"
cp "${BUILT_LIB}" "${VENDOR_LIB}"
echo "[livox] 已放置：${VENDOR_LIB}"
echo "[livox] 注意：该文件被 .gitignore 忽略，不会入库（正确——二进制不入库）"
