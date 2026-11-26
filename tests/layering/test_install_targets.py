"""install 目标必须真的存在于干净检出（集成缺陷回归）。

本地增量构建对"路径本地有、仓库没有"完全免疫，CI 却会直接失败。
`nvwa_lidar_sim_feed` 就因为在 CMakeLists 里装了 `launch/`——一个 git
根本不会跟踪的空目录——而在干净检出里构建失败。
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_install_targets_exist_in_tracked_tree() -> None:
    script = ROOT / "scripts" / "check_install_dirs.py"
    assert script.is_file(), "自检脚本缺失"
    result = subprocess.run(
        [sys.executable, str(script)],
        capture_output=True, text=True, cwd=ROOT, check=False)
    assert result.returncode == 0, (
        "有 install 规则指向干净检出里不存在的东西：\n"
        f"{result.stdout}\n{result.stderr}"
    )
