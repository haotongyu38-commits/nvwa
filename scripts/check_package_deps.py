#!/usr/bin/env python3
"""检查 package.xml 是否声明了所有**工作区内**的依赖。

守的问题
--------
CMakeLists 里 `find_package(nvwa_interfaces)`，但 package.xml 没写
`<depend>nvwa_interfaces</depend>`。本地能编过，因为 install 目录里早就装好
了这个包；**干净检出必然失败**：

    CMake Error at CMakeLists.txt:16 (find_package):
      By not providing "Findnvwa_interfaces.cmake" ...

原因很直接：colcon 靠 package.xml 的依赖关系决定构建顺序。没声明 = 不知道
要先建它 = 排在前面 = 找不到。这和 Livox SDK2 那份 .so 是同一类问题——
"本机碰巧能过，CI 和新同事的机器必挂"。

为什么只管工作区内的包
----------------------
`/opt/ros/humble` 里的包（rclcpp、nav_msgs、PCL、OpenCV…）由 ROS 环境提供，
find_package 总能找到，不会因为排序失败。它们缺声明影响的是 rosdep 安装，
是另一个问题，不在本检查范围内——这里只查**会硬失败**的那一类。

用法
----
    python3 scripts/check_package_deps.py            # 人读输出
    python3 scripts/check_package_deps.py --quiet    # 只在有问题时输出
"""

from __future__ import annotations

import argparse
import pathlib
import re
import sys
import xml.etree.ElementTree as ET

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]

# package.xml 里所有能表达"我依赖它"的标签
DEP_TAGS = (
    "depend",
    "build_depend",
    "build_export_depend",
    "exec_depend",
    "test_depend",
    "buildtool_depend",
)

# 这些不是工作区依赖的"包"，跳过
NON_PACKAGE = {
    "ament_cmake",
    "ament_cmake_auto",
    "ament_cmake_gtest",
    "ament_cmake_pytest",
    "ament_cmake_python",
    "ament_lint_auto",
    "ament_lint_common",
    "catkin",
}

FIND_RE = re.compile(r"(?:find_package|ament_target_dependencies|ament_export_dependencies)"
                     r"\s*\(([^)]*)\)", re.S)


def local_packages(root: pathlib.Path) -> dict[str, pathlib.Path]:
    """工作区内所有包：name -> 目录。"""
    found: dict[str, pathlib.Path] = {}
    for pkg_xml in root.rglob("package.xml"):
        try:
            parsed = ET.parse(pkg_xml).getroot()
        except ET.ParseError as exc:
            print(f"!! 无法解析 {pkg_xml}: {exc}", file=sys.stderr)
            continue
        name = (parsed.findtext("name") or pkg_xml.parent.name).strip()
        found[name] = pkg_xml.parent
    return found


def declared_deps(pkg_xml: pathlib.Path) -> set[str]:
    try:
        parsed = ET.parse(pkg_xml).getroot()
    except ET.ParseError:
        return set()
    deps: set[str] = set()
    for element in parsed:
        if element.tag in DEP_TAGS and element.text:
            deps.add(element.text.strip())
    return deps


def referenced_packages(cmakelists: pathlib.Path) -> set[str]:
    """CMakeLists 里引用的所有外部名字（find_package / ament_target_dependencies）。"""
    try:
        text = cmakelists.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return set()
    # 去掉注释行，避免把被注释掉的历史依赖算进来
    text = "\n".join(line for line in text.splitlines() if not line.strip().startswith("#"))
    names: set[str] = set()
    for arguments in FIND_RE.findall(text):
        for token in re.split(r"[\s,;]+", arguments):
            token = token.strip()
            # 跳过关键字与 REQUIRED / 条件表达式
            if not token or token in {"REQUIRED", "COMPONENTS", "PUBLIC", "PRIVATE", "INTERFACE"}:
                continue
            if not re.fullmatch(r"[A-Za-z0-9_]+", token):
                continue
            names.add(token)
    return names


def audit(root: pathlib.Path) -> list[tuple[str, list[str]]]:
    packages = local_packages(root)
    local_names = set(packages)
    problems: list[tuple[str, list[str]]] = []
    for name, pkg_dir in sorted(packages.items()):
        cmakelists = pkg_dir / "CMakeLists.txt"
        if not cmakelists.is_file():
            continue
        used = referenced_packages(cmakelists)
        declared = declared_deps(pkg_dir / "package.xml")
        # 只看工作区内的依赖：它们不声明就排不进正确顺序
        missing = sorted((used & local_names) - declared - {name} - NON_PACKAGE)
        if missing:
            problems.append((name, missing))
    return problems


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quiet", action="store_true", help="只在有问题时输出")
    args = parser.parse_args()

    problems = audit(REPO_ROOT)
    if not problems:
        if not args.quiet:
            print("[package-deps] OK：所有工作区内依赖都已在 package.xml 声明")
        return 0

    print("[package-deps] 发现未声明的工作区内依赖（干净构建会失败）：", file=sys.stderr)
    for name, missing in problems:
        print(f"  {name}: 缺 {', '.join(missing)}", file=sys.stderr)
    print(
        "\n在对应 package.xml 里补上 <depend>…</depend>。colcon 靠它决定构建顺序。",
        file=sys.stderr,
    )
    return 1


if __name__ == "__main__":
    sys.exit(main())
