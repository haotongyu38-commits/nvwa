"""标称场地参数的回归测试。

这些用例守两件事：
1. 派生量必须**算出来**，不能手抄（规则改了要跟着变）；
2. 官方常量之间的不一致必须以告警暴露，不许悄悄补齐。
"""

from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
GEN = REPO / "field" / "generators" / "gen_field_prior.py"


def _load():
    spec = importlib.util.spec_from_file_location("gen_field_prior", GEN)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def gen():
    return _load()


@pytest.fixture(scope="module")
def nominal(gen):
    consts, _ = gen.load_constants(gen.RULES)
    data, warnings, errors = gen.build(consts)
    assert not errors, f"官方常量自洽性检查失败：{errors}"
    return data, warnings


def test_ramp_slope_is_derived_not_copied(gen, nominal):
    """坡道角度必须由 高度/长度 算出来。"""
    consts, _ = gen.load_constants(gen.RULES)
    height = float(consts["FIELD.ramp_height_m"])
    length = float(consts["FIELD.ramp_length_m"])
    expected = math.degrees(math.atan2(height, length))

    data, _ = nominal
    assert data["ramp"]["slope_deg"] == pytest.approx(expected, abs=1e-4)
    # 顺带确认没有把「高度/长度」当成斜率（常见错误）
    assert data["ramp"]["slope_deg"] != pytest.approx(height / length, abs=1e-6)


def test_stair_totals_are_products(gen, nominal):
    consts, _ = gen.load_constants(gen.RULES)
    count = int(float(consts["FIELD.stair_count"]))
    rise = float(consts["FIELD.stair_rise_m"])
    tread = float(consts["FIELD.stair_tread_m"])

    data, _ = nominal
    assert data["stairs"]["total_rise_m"] == pytest.approx(count * rise, abs=1e-9)
    assert data["stairs"]["total_run_m"] == pytest.approx(count * tread, abs=1e-9)


def test_stair_height_mismatch_is_reported(gen, nominal):
    """当前官方常量里台阶总升高与平台高度不吻合，必须报出来而不是被抹平。"""
    _, warnings = nominal
    joined = " ".join(warnings)
    # 3 级 × 0.15 = 0.45，既不等于 0.6（一层）也不等于 0.3（层间）
    consts, _ = gen.load_constants(gen.RULES)
    total = int(float(consts["FIELD.stair_count"])) * float(consts["FIELD.stair_rise_m"])
    l1 = float(consts["FIELD.l1_height_m"])
    l2 = float(consts["FIELD.l2_height_m"])
    if abs(total - l1) > 1e-6 and abs(total - (l2 - l1)) > 1e-6:
        assert "台阶总升高" in joined
        assert nominal[0]["stairs"]["reachable_height"] == "UNRESOLVED"


def test_placement_stays_unknown(nominal):
    """标称参数不能冒充场地摆放。"""
    data, _ = nominal
    assert data["placement"] == "UNKNOWN", "场地在 map 中的位姿必须标明未知"
    assert "placement_note" in data


def test_tower_site_count_is_eight(nominal):
    data, _ = nominal
    assert data["tower"]["site_count"] == 8


def test_emitted_file_matches_generator(gen):
    """导出的 YAML 必须是生成器的产物，防止有人手改后与规则脱节。"""
    import yaml

    out = gen.OUT
    assert out.exists(), "先运行 python3 field/generators/gen_field_prior.py --emit"
    consts, _ = gen.load_constants(gen.RULES)
    fresh, _, errors = gen.build(consts)
    assert not errors
    on_disk = yaml.safe_load(out.read_text(encoding="utf-8"))
    for key in ("ramp", "stairs", "platforms", "field"):
        assert on_disk[key] == fresh[key], f"{key} 与生成器输出不一致，可能被手改"
