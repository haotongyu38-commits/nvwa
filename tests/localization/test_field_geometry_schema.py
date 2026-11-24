"""场地先验配置校验器的回归测试（A01）。

这些用例存在的理由：场地配置是两个模块（定位、八塔世界模型）共同的输入，
它一旦"半填"或填错，错误不会在这里暴露，而是变成赛场上"车开到错地方"。
所以校验器本身必须有测试，重点是**半填必须被判定为 UNKNOWN / 非法必须报错**。
"""
from __future__ import annotations

import importlib.util
import json
import math
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parent.parent.parent
GEN = REPO / "field" / "generators" / "validate_field.py"


def _load_module():
    spec = importlib.util.spec_from_file_location("validate_field", GEN)
    module = importlib.util.module_from_spec(spec)
    # dataclass 需要能按 __module__ 找回模块，必须先登记到 sys.modules
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


vf = _load_module()


def _valid_doc() -> dict:
    """一份**自洽**的示例配置。

    注意：这里的坐标是**测试用的假数据**，不代表真实赛场尺寸；
    真实数值只能来自官方图纸或实测，绝不从这里复制。
    """
    return {
        "frame_id": "map",
        "resolution_m": 0.05,
        "origin_xy": [-1.0, -1.0],
        "bounds_polygon": [[0, 0], [10, 0], [10, 8], [0, 8], [0, 0]],
        "elevation_zones": [
            {"id": "L0", "min_z_m": 0.0, "max_z_m": 0.2,
             "polygon": [[0, 0], [10, 0], [10, 8], [0, 8], [0, 0]]},
        ],
        "step_edges": [
            {"id": "S1", "p1": [0, 4], "p2": [10, 4], "rise_m": 0.15},
        ],
        "ramp_planes": [
            {"id": "R1", "polygon": [[0, 0], [1, 0], [1, 1], [0, 0]], "slope_deg": 12.5},
        ],
        "tower_sites": [{"site_id": i, "xy": [float(i), 0.0]} for i in range(1, 9)],
        "green_polygons": [{"id": "G1", "polygon": [[1, 1], [2, 1], [2, 2], [1, 1]]}],
        "pillars": [{"id": "P1", "xy": [3.0, 3.0], "radius_m": 0.12}],
        "topological_edges": [{"from_zone": "L0", "to_zone": "L0", "kind": "flat"}],
    }


def test_repository_config_is_unknown_not_invalid():
    """仓库里当前的配置是空壳：必须是 UNKNOWN，而不能判成"没问题"。"""
    doc = vf.load(vf.DEFAULT_PATH)
    rep = vf.validate(doc)
    assert rep.ok, rep.errors
    assert rep.status() == "UNKNOWN"
    assert any("tower_sites" in m for m in rep.missing)


def test_complete_config_is_known():
    rep = vf.validate(_valid_doc())
    assert rep.ok, rep.errors
    assert rep.status() == "KNOWN"


def test_seven_towers_is_error():
    doc = _valid_doc()
    doc["tower_sites"] = doc["tower_sites"][:7]
    rep = vf.validate(doc)
    assert not rep.ok
    assert any("正好 8 个" in e for e in rep.errors)


def test_duplicate_tower_id_is_error():
    doc = _valid_doc()
    doc["tower_sites"][7]["site_id"] = 1
    rep = vf.validate(doc)
    assert not rep.ok
    assert any("重复" in e or "覆盖 1..8" in e for e in rep.errors)


def test_tower_id_out_of_range_is_error():
    doc = _valid_doc()
    doc["tower_sites"][0]["site_id"] = 9
    rep = vf.validate(doc)
    assert not rep.ok
    assert any("1..8" in e for e in rep.errors)


def test_nan_coordinate_is_error():
    doc = _valid_doc()
    doc["tower_sites"][0]["xy"] = [math.nan, 0.0]
    rep = vf.validate(doc)
    assert not rep.ok
    assert any("NaN" in e for e in rep.errors)


def test_zone_with_inverted_heights_is_error():
    doc = _valid_doc()
    doc["elevation_zones"][0]["min_z_m"] = 0.5
    doc["elevation_zones"][0]["max_z_m"] = 0.1
    rep = vf.validate(doc)
    assert not rep.ok
    assert any("必须小于" in e for e in rep.errors)


def test_zero_resolution_is_error():
    doc = _valid_doc()
    doc["resolution_m"] = 0
    rep = vf.validate(doc)
    assert not rep.ok


def test_degenerate_polygon_is_error():
    doc = _valid_doc()
    doc["bounds_polygon"] = [[0, 0], [1, 1]]
    rep = vf.validate(doc)
    assert not rep.ok
    assert any("至少 3 个点" in e for e in rep.errors)


def test_zero_length_step_is_error():
    doc = _valid_doc()
    doc["step_edges"][0]["p2"] = doc["step_edges"][0]["p1"]
    rep = vf.validate(doc)
    assert not rep.ok
    assert any("边长为零" in e for e in rep.errors)


def test_missing_origin_is_unknown_not_ok():
    doc = _valid_doc()
    doc["origin_xy"] = None
    rep = vf.validate(doc)
    assert rep.ok
    assert rep.status() == "UNKNOWN"


def test_unknown_key_warns_only():
    doc = _valid_doc()
    doc["leftover_typo"] = 1
    rep = vf.validate(doc)
    assert rep.ok
    assert any("未识别的键" in w for w in rep.warnings)


def test_cli_strict_fails_on_incomplete(tmp_path):
    path = tmp_path / "field.yaml"
    path.write_text(yaml.safe_dump({"frame_id": "map", "resolution_m": 0.05,
                                    "origin_xy": None}), encoding="utf-8")
    plain = subprocess.run([sys.executable, str(GEN), str(path)],
                           capture_output=True, text=True)
    assert plain.returncode == 0, plain.stderr  # 平时允许留空
    strict = subprocess.run([sys.executable, str(GEN), str(path), "--strict"],
                            capture_output=True, text=True)
    assert strict.returncode == 1  # 发车前/CI 必须拦
    assert "未填全" in strict.stderr


def test_cli_json_reports_status():
    out = subprocess.run([sys.executable, str(GEN), "--json"],
                         capture_output=True, text=True, check=True)
    payload = json.loads(out.stdout)
    assert payload["status"] == "UNKNOWN"
    assert payload["errors"] == []
    assert payload["missing"]
