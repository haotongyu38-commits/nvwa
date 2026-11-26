"""厂商预编译库的可复现性（A53-F10）。

`.so` 是二进制，评审看不出它被换过。入库时的 SHA256 只有能被自动重算
才有意义，所以这里直接调校验脚本，而不是只检查文档里有没有那行字。
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_livox_sdk_matches_recorded_provenance() -> None:
    script = ROOT / "scripts" / "check_livox_sdk.py"
    assert script.is_file(), "校验脚本缺失"
    result = subprocess.run(
        [sys.executable, str(script)],
        capture_output=True, text=True, cwd=ROOT, check=False)
    assert result.returncode == 0, (
        "Livox SDK 入库内容与记录不一致：\n"
        f"{result.stdout}\n{result.stderr}"
    )


def test_provenance_doc_is_honest_about_architecture() -> None:
    """不能因为 amd64 编过了就声称所有平台都支持。"""
    doc = (ROOT / "docs" / "lidar" / "LIVOX_SDK_PROVENANCE.md").read_text(
        encoding="utf-8")
    assert "aarch64" in doc, "必须写明 aarch64 的状况"
    assert "只验证了 amd64" in doc or "仅 x86-64" in doc, "必须限定适用范围"
    assert "SHA256" in doc and "MIT" in doc, "来源、许可、校验值必须记录在案"
