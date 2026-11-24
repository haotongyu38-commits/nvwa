"""规则常量单一来源的守护测试。

两条防线：
  1. `rules.hpp`/`rules.cpp` 与镜像 `field/official_reference/rules_v3.yaml` 不许漂移；
  2. 镜像里必须能查到 V3 的几条关键数值（防止有人把生成器改成"什么都不提取也照样绿"）。
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
GENERATOR = REPO / "field/generators/gen_rules.py"
MIRROR = REPO / "field/official_reference/rules_v3.yaml"


def _run(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(GENERATOR), *args],
        capture_output=True,
        text=True,
        check=False,
    )


def test_mirror_matches_cpp_source() -> None:
    """改规则没重新生成镜像 -> 红。"""
    result = _run("--check")
    assert result.returncode == 0, (
        "rules.hpp/rules.cpp 与 rules_v3.yaml 不一致，请运行 "
        "`python3 field/generators/gen_rules.py --emit` 并提交镜像。\n"
        f"stdout={result.stdout}\nstderr={result.stderr}"
    )


@pytest.fixture(scope="module")
def constants() -> dict[str, object]:
    document = yaml.safe_load(MIRROR.read_text(encoding="utf-8"))
    return {entry["id"]: entry["value"] for entry in document["constants"]}


@pytest.mark.parametrize(
    ("constant_id", "expected"),
    [
        # V3 术语 13：五色石直径 207~213 mm、重 260~280 g（V2 的 200 mm/400~440 g 作废）
        ("STONE_DIAMETER_M", 0.21),
        ("STONE_DIAMETER_RANGE_M", [0.207, 0.213]),
        ("STONE_MASS_G", [260.0, 280.0]),
        # V3 术语 10/11：塔基/中段 600 g±20%
        ("FOUNDATION.mass_g", [480.0, 720.0]),
        ("MIDDLE.mass_g", [480.0, 720.0]),
        # V3 术语 20：托座深度不小于 60 mm（V2 的 100 mm 作废）
        ("FIELD.central_base_hole_depth_m", 0.06),
        # 层高：塔基 350 / 中段 350 / 塔顶 200
        ("TOWER.layer_heights_m", [0.35, 0.35, 0.2]),
    ],
)
def test_key_rule_values_present(constants: dict[str, object], constant_id: str, expected: object) -> None:
    assert constant_id in constants, f"镜像里缺少 {constant_id}"
    assert constants[constant_id] == expected, f"{constant_id} 期望 {expected}"


def test_top_mass_is_flagged_ambiguous() -> None:
    """塔顶重量正文（220 g±20%）与附录 1（200 g±20%）冲突，镜像必须标出来。"""
    document = yaml.safe_load(MIRROR.read_text(encoding="utf-8"))
    flagged = {entry["id"]: entry for entry in document["constants"] if entry["ambiguous"]}
    assert "TOP.mass_g" in flagged, (
        "塔顶重量是有歧义的常量，必须在镜像里标 ambiguous: true，"
        "否则下游会把它当成可靠的品类判据"
    )
    assert flagged["TOP.mass_g"]["ambiguity_reason"], "歧义必须写清楚冲突来源"
    # 反向断言：塔基/中段重量 600 g±20% 没有歧义，不许被顺手标红
    assert "FOUNDATION.mass_g" not in flagged
    assert "MIDDLE.mass_g" not in flagged
