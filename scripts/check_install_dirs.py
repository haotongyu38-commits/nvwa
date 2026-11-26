#!/usr/bin/env python3
"""检查 install(DIRECTORY/FILES) 指向的东西是否真的会被检出（A53 集成缺陷）。

为什么需要
----------
`install(DIRECTORY launch/ ...)` 指向一个**本地存在但未被版本控制**的目录时：

  * 本机增量构建一直成功（目录在），
  * 干净检出/CI 直接 `CMake Error: file INSTALL cannot find ...  /launch`。

`nvwa_lidar_sim_feed` 就踩了这个坑：`launch/` 是个空目录，git 根本不会跟踪空目录，
所以仓库里从来没有过它。这类缺陷本地永远复现不出来，只能靠静态检查。

判定方法：对每条 install 规则取出显式路径，要求它（或其下至少一个文件）
出现在 `git ls-files` 里。带变量展开或通配符的规则跳过，避免误报。
"""
from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# install(DIRECTORY x ...) / install(FILES x ...) / install(PROGRAMS x ...)
_RULE = re.compile(
    r"install\s*\(\s*(DIRECTORY|FILES|PROGRAMS)\s+([^)]*?)\)", re.S)


def tracked_files() -> set[str]:
    out = subprocess.run(
        ["git", "ls-files"], cwd=ROOT, capture_output=True, text=True, check=True)
    return set(out.stdout.split())


def candidate_paths(block: str) -> list[str]:
    """从规则体里取出显式路径（跳过变量与通配符）。"""
    paths = []
    for token in block.split():
        token = token.strip().strip('"')
        if not token or token in ("DESTINATION", "TYPE", "OPTIONAL",
                                  "USE_SOURCE_PERMISSIONS", "PATTERN",
                                  "EXCLUDE", "FILES_MATCHING", "PERMISSIONS"):
            continue
        if "$" in token or "*" in token or token.startswith("-"):
            continue
        if token.upper() in ("FILES", "PROGRAMS", "DIRECTORY", "LIBS"):
            continue
        paths.append(token)
    return paths


def main() -> int:
    tracked = tracked_files()
    problems: list[str] = []

    for cmake in sorted(ROOT.rglob("CMakeLists.txt")):
        if any(part in ("build", "install", "log") for part in cmake.parts):
            continue
        text = cmake.read_text(encoding="utf-8", errors="replace")
        for match in _RULE.finditer(text):
            kind, block = match.group(1), match.group(2)
            # OPTIONAL 是作者显式声明"这个目录可以不存在"，不算缺陷。
            if "OPTIONAL" in block:
                continue
            # 规则可能在 DESTINATION 之后还有内容，只取路径部分之前的片段
            head = block.split("DESTINATION")[0]
            for token in candidate_paths(head):
                if token.upper() == kind:
                    continue
                target = (cmake.parent / token).resolve()
                try:
                    rel = target.relative_to(ROOT)
                except ValueError:
                    continue   # 仓库外的路径，不归本检查
                if not target.exists():
                    problems.append(
                        f"{cmake.relative_to(ROOT)}: install({kind} {token}) "
                        f"指向不存在的路径")
                    continue
                prefix = str(rel).rstrip("/")
                has_tracked = any(
                    path == prefix or path.startswith(prefix + "/")
                    for path in tracked)
                if not has_tracked:
                    problems.append(
                        f"{cmake.relative_to(ROOT)}: install({kind} {token}) "
                        f"指向的 {rel} 里没有任何被版本控制的文件"
                        "（本地存在 = 干净检出会失败）")

    if problems:
        print("install 目标自检失败：", file=sys.stderr)
        for item in problems:
            print(f"  - {item}", file=sys.stderr)
        print(
            "\n本地增量构建看不出这类问题；要么把文件纳入版本控制，"
            "要么删掉这条安装规则。", file=sys.stderr)
        return 1

    print("install 目标自检通过：所有安装路径在干净检出中都存在")
    return 0


if __name__ == "__main__":
    sys.exit(main())
