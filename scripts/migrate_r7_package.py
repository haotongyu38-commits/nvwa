#!/usr/bin/env python3
"""把一个 R7 包从只读仓库复制到 nvwa 工作区，并按工作书做重命名。

铁律：
  * 源仓库**只读**：本脚本只做 shutil.copytree(src -> dest)，绝不写源目录；
  * 重命名只改三类东西：包名 / 命名空间 / include 路径前缀；**不改算法逻辑**；
  * 复制完立刻能 `colcon build`，测试跟着一起搬（测试是迁移的验收依据，不许丢）。

用法：
  scripts/migrate_r7_package.py <src_rel> <dest_rel> [--dry-run]

例：
  scripts/migrate_r7_package.py custom/perception/meic_vision_core \\
      nvwa_br/nvwa_br_perception/nvwa_br_perception_core
"""
from __future__ import annotations

import argparse
import os
import re
import shutil
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
R7_ROOT = Path(os.environ.get("NVWA_R7_ROOT", "/data/workspace/nvwa_vision/src"))

# 旧包名 -> (新包名, 旧命名空间, 新命名空间)
# 顺序有意义：长名字优先替换，避免 meic_vision_common 被 meic_vision 前缀规则吃掉。
PACKAGE_MAP: dict[str, tuple[str, str | None, str | None]] = {
    "meic_vision_common": ("nvwa_facts", "meic_vision_common", "nvwa::facts"),
    "meic_vision_msgs": ("nvwa_interfaces", None, None),
    "meic_vision_core": ("nvwa_br_perception_core", "meic_vision_core", "nvwa::perception"),
    "meic_vision_detector": ("nvwa_br_detector", "meic_vision_detector", "nvwa::detector"),
    "meic_vision_devtools": ("nvwa_devtools", "meic_vision_devtools", "nvwa::devtools"),
    "meic_vision_servo": ("nvwa_tr_servo", "meic_vision_servo", "nvwa::servo"),
    "meic_vision_stone": ("nvwa_tr_stone", "meic_vision_stone", "nvwa::stone"),
    "meic_vision_bringup": ("nvwa_br_bringup", "meic_vision_bringup", "nvwa::bringup"),
    "meic_logo_pnp": ("meic_logo_pnp", "meic_logo_pnp", "nvwa::logo"),
    "nuwa_mission_runner": (
        "nvwa_br_mission_runner",
        "nuwa_mission_runner",
        "nvwa::mission",
    ),
}

# 这些后缀里出现 "xxx::yyy" 是 **CMake target 名**，不是 C++ 命名空间。
# 踩过：把 meic_vision_common::meic_vision_common 改成了 nvwa::facts::nvwa_facts，
# find_package 能找到包却链不上 target。
NO_NAMESPACE_SUFFIXES = {".txt", ".cmake", ".xml", ".yaml", ".yml", ".json", ".sh",
                         ".cfg", ".action", ".srv", ".msg"}

TEXT_SUFFIXES = {".hpp", ".h", ".cpp", ".cc", ".py", ".xml", ".txt", ".yaml", ".yml",
                 ".json", ".md", ".cfg", ".msg", ".srv", ".action", ".in", ".sh", ".cmake"}


def rewrite_text(text: str, suffix: str = "") -> str:
    """顺序很重要：先命名空间，再包名。

    反例（踩过）：先替换包名会把 `namespace meic_vision_common` 变成
    `namespace nvwa_facts`（非法嵌套名），后面再想改命名空间就找不到目标了。
    """
    # 1) 命名空间：声明、限定引用、结尾注释（CMake/XML/YAML 里不做，见上面注释）
    namespace_allowed = suffix not in NO_NAMESPACE_SUFFIXES
    for old in sorted(PACKAGE_MAP, key=len, reverse=True):
        if not namespace_allowed:
            break
        _, old_ns, new_ns = PACKAGE_MAP[old]
        if not old_ns or not new_ns:
            continue
        # 只吃空格：`\s+` 会跨行，把 `}  // namespace` + 下一行的限定名并成一句
        # `namespace nvwa::detector::LogoSourceSample ...`，签名被注释掉。
        text = re.sub(
            rf"\bnamespace[ \t]+{re.escape(old_ns)}\b", f"namespace {new_ns}", text)
        text = text.replace(f"{old_ns}::", f"{new_ns}::")
        # 闭合注释：只允许同一行内匹配。踩过——`\s*` 会吃换行，把下一行的
        # `nvwa::detector::LogoSourceSample MeicVisionNode::f(` 整段并进注释，编译才炸。
        text = re.sub(
            rf"(//[ \t]*namespace[ \t]+){re.escape(old_ns)}\b", rf"\g<1>{new_ns}", text)
    # 1.5) 命名空间别名：`namespace common = meic_vision_common;` 必须指向新命名空间，
    #      否则会变成 `namespace common = nvwa_facts;`（nvwa_facts 是包名不是命名空间）。
    for old in sorted(PACKAGE_MAP, key=len, reverse=True):
        _, _, new_ns = PACKAGE_MAP[old]
        if not new_ns:
            continue
        text = re.sub(
            rf"\bnamespace\s+(\w+)\s*=\s*{re.escape(old)}\s*;",
            rf"namespace \1 = {new_ns};",
            text,
        )
    # 2) include 路径前缀（"meic_vision_common/..." -> "nvwa_facts/..."）
    for old in sorted(PACKAGE_MAP, key=len, reverse=True):
        new, _, _ = PACKAGE_MAP[old]
        text = text.replace(f'"{old}/', f'"{new}/')
    # 3) 其余包名（package.xml / CMake project / 话题名 / 文档）
    for old in sorted(PACKAGE_MAP, key=len, reverse=True):
        new, _, _ = PACKAGE_MAP[old]
        if old != new:
            text = text.replace(old, new)
    return text


def map_path_part(part: str) -> str:
    """目录名里出现的旧包名也一起改名（例如 include/meic_vision_common/）。"""
    new, _, _ = PACKAGE_MAP.get(part, (part, None, None))
    return new


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("src_rel")
    parser.add_argument("dest_rel")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    src = (R7_ROOT / args.src_rel).resolve()
    dest = (REPO_ROOT / args.dest_rel).resolve()

    if not src.is_dir():
        print(f"源目录不存在：{src}", file=sys.stderr)
        return 2

    # 只读自证：源必须在 R7 根下，且不允许 dest 落在源里。
    if R7_ROOT.resolve() not in src.parents:
        print(f"拒绝：源不在只读仓库内：{src}", file=sys.stderr)
        return 2
    if dest == src or src in dest.parents:
        print("拒绝：目标落在源仓库内（会污染只读仓库）", file=sys.stderr)
        return 2

    copied, rewritten = 0, 0
    for path in sorted(src.rglob("*")):
        if any(part in {".git", "build", "install", "log", "__pycache__", ".pytest_cache"}
               for part in path.relative_to(src).parts):
            continue
        rel = path.relative_to(src)
        target = dest.joinpath(*(map_path_part(part) for part in rel.parts))
        if path.is_dir():
            if not args.dry_run:
                target.mkdir(parents=True, exist_ok=True)
            continue
        copied += 1
        if args.dry_run:
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        if path.suffix in TEXT_SUFFIXES:
            raw = path.read_text(encoding="utf-8", errors="surrogateescape")
            new_text = rewrite_text(raw, path.suffix)
            if new_text != raw:
                rewritten += 1
            target.write_text(new_text, encoding="utf-8", errors="surrogateescape")
        else:
            shutil.copy2(path, target)

    print(f"{args.src_rel} -> {args.dest_rel}: 复制 {copied} 个文件，改写 {rewritten} 个")
    return 0


if __name__ == "__main__":
    sys.exit(main())
