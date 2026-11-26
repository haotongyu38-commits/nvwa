#!/usr/bin/env python3
"""校验入库的 Livox SDK 预编译库（A53-F10）。

为什么需要这个脚本
------------------
`.so` 是二进制，代码评审看不出它被换过。入库时记录的 SHA256 只有在
**每次都能自动重算比对**时才起作用；否则那份记录只是文档里的一行字。

本脚本做三件事：
  1. 重算 SHA256，与 `docs/lidar/LIVOX_SDK_PROVENANCE.md` 里记录的比对；
  2. 读 SDK 头文件里的版本宏，确认与记录一致（防止头文件与库不同步）；
  3. 检查其它架构的库是否存在——不存在就明确说明"该架构未验证"，
     而不是让 CMake 在链接期抛一个看不懂的错。

失败即表示"入库的东西和记录不一致"，应先查清来源再更新记录，
而不是直接把新值抄进去。
"""
from __future__ import annotations

import hashlib
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SDK_DIR = (
    ROOT / "nvwa_br" / "nvwa_br_localization" / "livox_ros_driver2" / "Livox-SDK2"
)
DOC = ROOT / "docs" / "lidar" / "LIVOX_SDK_PROVENANCE.md"

EXPECTED_SHA256 = "514ff1c16904589cf7a0b69585397d9a054e4ac72041087053fcb3ff726673d9"
EXPECTED_SIZE = 1_210_128
EXPECTED_SDK_VERSION = (1, 2, 5)


def sha256_of(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def declared_sdk_version() -> tuple[int, ...] | None:
    header = SDK_DIR / "include" / "livox_lidar_def.h"
    if not header.is_file():
        return None
    text = header.read_text(encoding="utf-8", errors="replace")
    parts = []
    for name in ("MAJOR", "MINOR", "PATCH"):
        match = re.search(
            rf"#define\s+LIVOX_LIDAR_SDK_{name}_VERSION\s+(\d+)", text)
        if not match:
            return None
        parts.append(int(match.group(1)))
    return tuple(parts)


def main() -> int:
    problems: list[str] = []

    library = SDK_DIR / "lib" / "amd64" / "liblivox_lidar_sdk_shared.so"
    if not library.is_file():
        print(f"[FAIL] 找不到入库的 amd64 库：{library}", file=sys.stderr)
        return 1

    size = library.stat().st_size
    if size != EXPECTED_SIZE:
        problems.append(
            f"文件大小 {size} != 记录值 {EXPECTED_SIZE}")

    actual = sha256_of(library)
    if actual != EXPECTED_SHA256:
        problems.append(
            f"SHA256 不匹配：\n    实际 {actual}\n    记录 {EXPECTED_SHA256}")

    doc_text = DOC.read_text(encoding="utf-8") if DOC.is_file() else ""
    if EXPECTED_SHA256 not in doc_text:
        problems.append(
            f"{DOC.relative_to(ROOT)} 里没有记录当前 SHA256，"
            "文档与实际入库内容脱节")

    version = declared_sdk_version()
    if version is None:
        problems.append("读不到 SDK 版本宏，头文件可能缺失或结构变了")
    elif version != EXPECTED_SDK_VERSION:
        problems.append(
            f"头文件版本 {version} != 记录值 {EXPECTED_SDK_VERSION}："
            "头文件与二进制可能不同步")

    # 其它架构：只报告"未验证"，不冒充支持。
    other_arches = [
        d.name for d in (SDK_DIR / "lib").iterdir()
        if d.is_dir() and d.name != "amd64"
    ] if (SDK_DIR / "lib").is_dir() else []

    if problems:
        print("Livox SDK 校验失败：", file=sys.stderr)
        for item in problems:
            print(f"  - {item}", file=sys.stderr)
        print(
            "\n先查清来源再更新记录，不要直接把新值抄进文档。",
            file=sys.stderr)
        return 1

    print(f"Livox SDK amd64 校验通过：SHA256 {actual[:16]}…，"
          f"{size} 字节，头文件版本 {'.'.join(map(str, version))}")
    for arch in other_arches:
        tracked = arch == "amd64"
        print(
            f"  注意：lib/{arch}/ 在工作树中存在，但本仓库只验证并跟踪 amd64。"
            f"{arch} 是否可用未经证实，不得据此声称该架构受支持。")
    print("  仅验证了 x86-64；aarch64 需另行提供库并补记来源与 SHA256。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
