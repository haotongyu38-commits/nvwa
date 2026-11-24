#!/usr/bin/env python3
"""迁移后必须做的两处"布局补丁"。

这些不是算法改动，纯粹因为**目录布局变了**（工作书要求的新布局 ≠ R7 原布局），
所以硬编码的相对路径必须跟着改。全部登记在 docs/migration/migration_manifest.yaml
的 `layout_path_fix` 类目里。

幂等：跑多少次结果一样。每次重跑 migrate_r7_package.py 之后都要跑一次本脚本。
"""
from __future__ import annotations

import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent

PATCHES: list[tuple[str, str, str, str]] = [
    (
        "nvwa_common/nvwa_facts/src/config.cpp",
        '  const std::array<std::string, 2> relatives{{\n'
        '    "src/action/bringup/nvwa_br_bringup/config/vision.yaml",\n'
        '    "action/bringup/nvwa_br_bringup/config/vision.yaml",\n',
        '  // 布局变了：R7 是 src/action/bringup/...，新工程是 nvwa_br/nvwa_br_bringup/config/。\n'
        '  // 这是迁移里唯一允许改的非算法代码（路径解析回退表）。\n'
        '  const std::array<std::string, 2> relatives{{\n'
        '    "nvwa_br/nvwa_br_bringup/config/vision.yaml",\n'
        '    "config/vision.yaml",\n',
        "config 回退路径 -> 新布局",
    ),
    (
        "nvwa_tr/nvwa_tr_perception/meic_logo_pnp/CMakeLists.txt",
        "${CMAKE_CURRENT_SOURCE_DIR}/../../control/nvwa_tr_servo",
        "${CMAKE_CURRENT_SOURCE_DIR}/../nvwa_tr_servo",
        "meic_logo_pnp 复用 servo 源码：两者在新布局里是兄弟目录",
    ),
]


def main() -> int:
    failures = 0
    for relative, old, new, why in PATCHES:
        path = REPO / relative
        if not path.is_file():
            print(f"[跳过] 文件不存在：{relative}")
            continue
        text = path.read_text(encoding="utf-8")
        if new in text:
            print(f"[已打] {relative} —— {why}")
            continue
        if old not in text:
            print(f"[失败] {relative} —— 找不到待替换片段（{why}）", file=sys.stderr)
            failures += 1
            continue
        path.write_text(text.replace(old, new), encoding="utf-8")
        print(f"[打好] {relative} —— {why}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
