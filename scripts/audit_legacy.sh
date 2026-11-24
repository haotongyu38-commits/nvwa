#!/usr/bin/env bash
# 只读审计旧仓库：只做统计与哈希，绝不写入。
# 用途：迁移前留证据、迁移后核对"源仓库没被动过"。
set -euo pipefail

R7="${NVWA_R7_ROOT:-/data/workspace/nvwa_vision}"
R8="${NVWA_R8_ROOT:-/data/workspace/nvwa_update}"

audit_one() {
  local path="$1" name="$2"
  echo "=== ${name}：${path} ==="
  if [[ ! -d "${path}" ]]; then
    echo "（不存在，跳过）"
    return
  fi
  git -C "${path}" rev-parse --short HEAD 2>/dev/null | sed 's/^/HEAD: /' || true
  git -C "${path}" rev-parse --abbrev-ref HEAD 2>/dev/null | sed 's/^/branch: /' || true
  git -C "${path}" status --porcelain 2>/dev/null | wc -l | sed 's/^/未提交文件数: /' || true
  find "${path}" -name '*.hpp' -o -name '*.cpp' -o -name '*.py' 2>/dev/null |
    grep -v '/\.git/' | wc -l | sed 's/^/源码文件数: /' || true
  echo
}

audit_one "${R7}" "R7 nvwa_vision"
audit_one "${R8}" "R8 nvwa_update"

echo "本脚本全程只读：只用 git rev-parse / status 与 find。"
