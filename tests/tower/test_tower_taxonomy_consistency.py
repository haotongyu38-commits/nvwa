"""塔结构类别：30 结构类 / 3 训练类 / 34 数据集 profile 三个数字不许混用。

这个测试存在的理由：审计里已经出现过把"34 个采集 profile"当成"34 个结构类别"的误读。
一旦有人为了凑数把 SHIFT profile 写进 TOWER_CLASSES，计分口径就错了（多出 4 个不存在的
塔结构），所以这里把三个计数都钉死。
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
TAXONOMY_DIR = REPO / "nvwa_br/nvwa_br_perception/tower_structure"
GENERATOR = REPO / "field/generators/gen_tower_classes.py"
OFFICIAL = REPO / "field/official_reference/tower_classes_official.yaml"

sys.path.insert(0, str(TAXONOMY_DIR))
import tower_taxonomy  # noqa: E402  （迁移过来的 R8 模块，路径见 migration_manifest）


def test_structural_class_count() -> None:
    assert len(tower_taxonomy.TOWER_CLASSES) == 30


def test_yolo_class_count() -> None:
    assert len(tower_taxonomy.YOLO_CLASSES) == 3
    assert set(tower_taxonomy.YOLO_CLASSES.values()) == {"block350_red", "block350_blue", "top200"}


def test_kpt_shape_is_eight_by_three() -> None:
    assert tuple(tower_taxonomy.KPT_SHAPE) == (8, 3)


def test_official_mirror_up_to_date() -> None:
    result = subprocess.run(
        [sys.executable, str(GENERATOR), "--check"], capture_output=True, text=True, check=False
    )
    assert result.returncode == 0, (
        "tower_classes_official.yaml 与 tower_taxonomy.py 不一致，请运行 "
        "`python3 field/generators/gen_tower_classes.py --emit`。\n"
        f"stdout={result.stdout}\nstderr={result.stderr}"
    )


@pytest.fixture(scope="module")
def official() -> dict:
    return yaml.safe_load(OFFICIAL.read_text(encoding="utf-8"))


def test_no_shift_profile_leaks_into_structural_classes(official: dict) -> None:
    structural = {entry["name"] for entry in official["structural_classes"]}
    assert len(structural) == 30
    leaked = {name for name in structural if name.endswith("_SHIFT")}
    assert not leaked, f"*_SHIFT 是采集 profile，不许进结构类别：{leaked}"


def test_dataset_profiles_are_thirty_plus_four(official: dict) -> None:
    profiles = official["dataset_profiles"]
    assert len(profiles) == 34
    shift = [entry["name"] for entry in profiles if entry["name"].endswith("_SHIFT")]
    assert sorted(shift) == ["BB_SHIFT", "BR_SHIFT", "RB_SHIFT", "RR_SHIFT"]
    # 30 个结构类别必须都能在 profile 名单里找到同名条目
    structural = {entry["name"] for entry in official["structural_classes"]}
    names = {entry["name"] for entry in profiles}
    assert structural <= names


def test_top_mixed_red_requires_frame_source() -> None:
    """混合红顶（TOP_MIXED_RED_*）必须靠外部参考系定朝向，R8 明确不允许用视觉标记。"""
    doc = (REPO / "docs/r8_reference/tower_taxonomy.md").read_text(encoding="utf-8")
    assert "TOP_MIXED_RED" in doc
    for source in ("TABLE_EDGE", "MAP", "JIG", "UNKNOWN"):
        assert source in doc, f"缺少 tower_frame_source 取值 {source}"
    assert "AprilTag" in doc, "R8 禁止用 AprilTag 的约束必须留在文档里"


def test_triple_layer_variants_cover_all_six_top_states(official: dict) -> None:
    """三层塔 = 4 种颜色顺序 × 6 种塔顶状态 = 24 类；少一类就说明生成逻辑退化了。"""
    names = {entry["name"] for entry in official["structural_classes"]}
    for order in ("RR", "RB", "BR", "BB"):
        for variant in (
            f"{order}_TOP_R",
            f"{order}_TOP_B",
            f"{order}_TOP_MIXED_RED_POS_X",
            f"{order}_TOP_MIXED_RED_NEG_X",
            f"{order}_TOP_MIXED_RED_POS_Y",
            f"{order}_TOP_MIXED_RED_NEG_Y",
        ):
            assert variant in names, f"缺少结构类别 {variant}"
