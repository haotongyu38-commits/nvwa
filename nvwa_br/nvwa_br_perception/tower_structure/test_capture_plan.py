#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""capture_plan 单测：预算、机位网格、场景→结构映射、进度统计

预算和场景表是**外部契约**（采集同学照着拍、报告里按这个对账），
所以逐条硬写进测试，不能由代码自己生成再自己断言。

直接跑：python3 test_capture_plan.py
"""

from __future__ import annotations

import json
import tempfile
from pathlib import Path

import yaml

import capture_plan as cp
from tower_taxonomy import TOWER_CLASSES

#: 规范里逐条给出的 15 个场景预算（必须一字不差）
EXPECTED_BUDGETS = [
    ("S01", "R", 150),
    ("S02", "B", 150),
    ("S03", "TOP", 150),
    ("S04", "RR", 150),
    ("S05", "RB", 150),
    ("S06", "BR", 150),
    ("S07", "BB", 150),
    ("S08", "RR_TOP", 150),
    ("S09", "RB_TOP", 150),
    ("S10", "BR_TOP", 150),
    ("S11", "BB_TOP", 150),
    ("S12", "ALIGNED", 150),
    ("S13", "MISALIGNED", 150),
    ("S14", "OCCLUDED", 150),
    ("S15", "EMPTY", 150),
]


# --------------------------------------------------------------------------- #
def test_fifteen_scenarios_exact():
    got = [(s.sid, s.key, s.budget) for s in cp.SCENARIOS]
    assert got == EXPECTED_BUDGETS, f"\n实际 {got}\n期望 {EXPECTED_BUDGETS}"


def test_total_budget():
    assert cp.TOTAL_BUDGET == 2250, cp.TOTAL_BUDGET   # 15 × 150（有效帧）


def test_ids_and_keys_unique():
    assert len({s.sid for s in cp.SCENARIOS}) == 15
    assert len({s.key for s in cp.SCENARIOS}) == 15


def test_view_grid_is_5x3():
    cells = cp.view_cells()
    assert len(cells) == 15 and len(set(cells)) == 15
    assert sum(1 for c in cells if c[1] == "high") == 5


def test_per_view_target_covers_budget():
    for s in cp.SCENARIOS:
        per = s.per_view_target()
        assert per * 15 >= s.budget, f"{s.sid} {per}×15 < {s.budget}"
        assert per * 15 - s.budget < 15, f"{s.sid} 取整过头"
        # 与 ceil 定义一致
        import math
        assert per == math.ceil(s.budget / 15)


def test_maps_to_all_exist_in_taxonomy():
    """场景映射到的结构名必须真的在 30 类里 —— 否则报告对不上账。"""
    for s in cp.SCENARIOS:
        for name in s.maps_to:
            assert name in TOWER_CLASSES, f"{s.sid} 映射到不存在的结构 {name}"


def test_top_only_scenario_maps_to_nothing():
    """单塔顶在 30 类里不存在（判 INVALID_STRUCTURE），这是设计而非疏漏。"""
    s = cp.resolve_scenario("S03")
    assert s.maps_to == ()
    assert s.key == "TOP"
    assert s.instances == ("top200",)


def test_three_layer_scenarios_cover_six_top_states():
    for key in ("RR_TOP", "RB_TOP", "BR_TOP", "BB_TOP"):
        s = cp.resolve_scenario(key)
        assert len(s.maps_to) == 6, f"{key} 应覆盖 6 种塔顶状态，实际 {s.maps_to}"
        assert all(m.endswith(("_TOP_R", "_TOP_B")) or "_TOP_MIXED_RED_" in m
                   for m in s.maps_to)


def test_cross_cutting_scenarios():
    for key in ("ALIGNED", "MISALIGNED", "OCCLUDED", "EMPTY"):
        assert cp.resolve_scenario(key).cross_cutting is True, key
    assert cp.resolve_scenario("EMPTY").instances == ()
    assert cp.resolve_scenario("EMPTY").maps_to == ()


def test_resolve_scenario_variants():
    assert cp.resolve_scenario("S04").key == "RR"
    assert cp.resolve_scenario("s04").key == "RR"
    assert cp.resolve_scenario("rr").key == "RR"
    assert cp.resolve_scenario(" RR ").key == "RR"


def test_resolve_scenario_typo_hint():
    try:
        cp.resolve_scenario("RR_TOPX")
    except KeyError as exc:
        assert "RR_TOP" in str(exc), str(exc)
    else:
        raise AssertionError("拼错必须报错")


def test_prefix_and_session_shape():
    s = cp.resolve_scenario("S13")
    assert s.prefix == "s13_misaligned_"
    assert s.session_stem == "S13_MISALIGNED"
    assert s.as_dict()["session"].endswith("_001")


# --------------------------------------------------------------------------- #
def _write_session(root: Path, name: str, captured: int, scenario=None, view=None,
                   files: int = 0, profile=None) -> None:
    """造一个 session。files>0 时按"磁盘上的图"造文件，用于验证统计口径。"""
    d = root / name
    (d / "rgb").mkdir(parents=True, exist_ok=True)
    payload = {"session": name, "counts": {"captured": captured}}
    if scenario:
        payload["capture_scenario"] = {"sid": scenario, "view": view or {}}
    if profile:
        payload["tower_profile"] = {"name": profile, "expected": None}
    (d / "manifest.json").write_text(json.dumps(payload), encoding="utf-8")
    for i in range(files):
        (d / "rgb" / f"img_{i:05d}.png").write_bytes(b"")


def test_progress_counts_by_scenario_and_view():
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        _write_session(root, "S04_RR_001", 10, "S04", {"yaw": "front", "pitch": "low"})
        _write_session(root, "S04_RR_002", 8, "S04", {"yaw": "left30", "pitch": "low"})
        _write_session(root, "S01_R_001", 100, "S01", {"yaw": "front", "pitch": "high"})
        prog = cp.scan_progress(root)

        assert prog.total_for("S04") == 18
        assert prog.by_sid["S04"].sessions == 2
        assert prog.by_sid["S04"].by_view[("front", "low")] == 10
        assert prog.total_for("S01") == 100
        assert prog.total_for("S05") == 0
        assert prog.untagged == 0 and prog.missing_view == 0


def test_progress_flags_untagged_and_missing_view():
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        _write_session(root, "manual_batch", 40)                 # 完全没标场景
        _write_session(root, "S04_RR_009", 12, "S04", {})        # 有场景没机位
        _write_session(root, "S05_RB_001", 6, "S05", {"yaw": "front", "pitch": "mid"})
        prog = cp.scan_progress(root)

        assert prog.untagged == 40
        assert prog.untagged_sessions == ["manual_batch"]
        assert prog.missing_view == 12
        assert prog.total_for("S04") == 12
        assert prog.total_for("S05") == 6


def test_progress_ignores_empty_and_broken():
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        _write_session(root, "S04_RR_003", 0, "S04")            # 0 张不算
        bad = root / "broken"
        bad.mkdir()
        (bad / "manifest.json").write_text("{不是 json", encoding="utf-8")
        prog = cp.scan_progress(root)
        assert prog.total_for("S04") == 0
        assert prog.untagged == 0


def test_progress_missing_dir_is_safe():
    prog = cp.scan_progress(Path("/tmp/definitely_not_here_12345"))
    assert prog.total_for("S01") == 0 and prog.untagged == 0


# --------------------------------------------------------------------------- #
def test_progress_counts_from_disk_not_manifest():
    """同一目录跑两轮：manifest 只记本轮（120），磁盘上是 240。以磁盘为准。"""
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        _write_session(root, "S04_RR_001", 120, "S04", {"yaw": "front", "pitch": "low"},
                       files=240)
        prog = cp.scan_progress(root)
        assert prog.total_for("S04") == 240, prog.total_for("S04")


def test_progress_falls_back_to_disk_frames_when_no_images():
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        d = root / "S05_RB_001"
        d.mkdir(parents=True)
        (d / "manifest.json").write_text(json.dumps({
            "session": "S05_RB_001", "counts": {"captured": 99},
            "capture_scenario": {"sid": "S05", "view": {}}}), encoding="utf-8")
        (d / "frames.jsonl").write_text("{}\n{}\n{}\n", encoding="utf-8")
        prog = cp.scan_progress(root)
        assert prog.total_for("S05") == 3, prog.total_for("S05")


def test_progress_profile_fallback_to_scenario():
    """--profile 拍的老批次：靠 tower_profile 反推场景，不能算成未标。"""
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        _write_session(root, "R_001", 120, None, None, files=120, profile="R")
        _write_session(root, "B_001", 120, None, None, files=120, profile="B")
        _write_session(root, "RR_TOP_R_001", 30, None, None, files=30, profile="RR_TOP_R")
        prog = cp.scan_progress(root)
        assert prog.total_for("S01") == 120
        assert prog.total_for("S02") == 120
        assert prog.total_for("S08") == 30, prog.total_for("S08")
        assert prog.from_profile == 270
        assert prog.untagged == 0


def test_progress_alias_beats_profile():
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        _write_session(root, "RR_aligned_001", 120, None, None, files=120)
        prog = cp.scan_progress(root, aliases={"RR_aligned_001": "S12"})
        assert prog.total_for("S12") == 120
        assert prog.from_alias == 120
        assert prog.untagged == 0


def test_progress_unmapped_stays_untagged():
    with tempfile.TemporaryDirectory() as td:
        root = Path(td)
        _write_session(root, "RR_aligned_001", 120, None, None, files=120)
        prog = cp.scan_progress(root, aliases={})
        assert prog.untagged == 120
        assert prog.untagged_sessions == ["RR_aligned_001"]


def test_profile_to_scenario_map():
    m = cp._profile_to_scenario()
    assert m["R"] == "S01" and m["B"] == "S02"
    assert m["RR"] == "S04" and m["RB"] == "S05" and m["BR"] == "S06" and m["BB"] == "S07"
    assert m["RR_TOP_R"] == "S08" and m["BB_TOP_MIXED_RED_POS_X"] == "S11"
    assert m["_EMPTY"] == "S15" and m["_OCCLUDED"] == "S14"
    # 跨结构场景不该被任何单一结构反推到
    assert "S12" not in m.values() and "S13" not in m.values()


def test_load_aliases_missing_file_is_safe():
    assert cp.load_aliases(Path("/tmp/definitely_no_alias_98765.json")) == {}


# --------------------------------------------------------------------------- #
def test_priority_covers_all_15_once():
    assert sorted(cp.PRIORITY) == sorted(s.sid for s in cp.SCENARIOS)
    assert cp.PRIORITY[0] == "S01", "试验批必须先拍，它是质量闸门"
    assert cp.PRIORITY[1] == "S03", "top200 只有一批数据来源，要早拍"


def test_cell_order_is_pitch_major():
    """先按俯仰分组，同高度连续拍 5 个偏航，少升降三脚架。"""
    order = cp._CELL_ORDER
    assert len(order) == 15 and len(set(order)) == 15
    assert [c[1] for c in order[:5]] == ["low"] * 5
    assert [c[1] for c in order[5:10]] == ["mid"] * 5
    assert [c[1] for c in order[10:]] == ["high"] * 5
    assert [c[0] for c in order[:5]] == [y for (y, _l, _d) in cp.YAW_VIEWS]


def test_next_cell_on_empty_progress():
    prog = cp.Progress(by_sid={s.sid: cp.ScenarioProgress(s.sid) for s in cp.SCENARIOS})
    s, cell, remaining = cp.next_cell(prog)
    assert s.sid == "S01" and cell == ("front", "low")
    assert remaining == s.per_view_target() == 10


def test_next_cell_advances_after_cell_filled():
    prog = cp.Progress(by_sid={s.sid: cp.ScenarioProgress(s.sid) for s in cp.SCENARIOS})
    s01 = cp.SCENARIO_BY_SID["S01"]
    prog.by_sid["S01"].by_view[("front", "low")] = s01.per_view_target()
    s, cell, _ = cp.next_cell(prog)
    assert s.sid == "S01" and cell == ("left30", "low")     # 同高度下一个偏航


def test_next_cell_moves_to_next_scenario():
    prog = cp.Progress(by_sid={s.sid: cp.ScenarioProgress(s.sid) for s in cp.SCENARIOS})
    for cell in cp.view_cells():
        prog.by_sid["S01"].by_view[cell] = cp.SCENARIO_BY_SID["S01"].per_view_target()
    s, cell, _ = cp.next_cell(prog)
    assert s.sid == "S03", s.sid


def test_next_cell_returns_none_when_done():
    prog = cp.Progress(by_sid={s.sid: cp.ScenarioProgress(s.sid) for s in cp.SCENARIOS})
    for sc in cp.SCENARIOS:
        for cell in cp.view_cells():
            prog.by_sid[sc.sid].by_view[cell] = sc.per_view_target()
    assert cp.next_cell(prog) is None


# --------------------------------------------------------------------------- #
# 库存相关：块的数量直接决定哪些场景能拍、30 类能覆盖多少
# --------------------------------------------------------------------------- #
INV_2R1B1T = {"red": 2, "blue": 1, "top": 1}
INV_FULL = {"red": 2, "blue": 2, "top": 1}


def test_needs_derived_from_instances():
    assert cp.resolve_scenario("S01").needs == {"red": 1}
    assert cp.resolve_scenario("S04").needs == {"red": 2}
    assert cp.resolve_scenario("S09").needs == {"red": 1, "blue": 1, "top": 1}
    assert cp.resolve_scenario("S15").needs == {}


def test_missing_reports_shortfall():
    assert cp.resolve_scenario("S07").missing(INV_2R1B1T) == {"blue": 1}
    assert cp.resolve_scenario("S11").missing(INV_2R1B1T) == {"blue": 1}
    assert cp.resolve_scenario("S04").missing(INV_2R1B1T) == {}
    assert cp.resolve_scenario("S07").missing(INV_FULL) == {}


def test_default_inventory_matches_user_stock():
    """现场库存写死在 DEFAULT_INVENTORY：2 红 + 1 蓝 + 1 顶。"""
    assert cp.DEFAULT_INVENTORY == INV_2R1B1T
    ok = [s.sid for s in cp.SCENARIOS if s.available(cp.DEFAULT_INVENTORY)]
    assert len(ok) == 13, ok
    assert "S07" not in ok and "S11" not in ok


def test_class_needs_parsing():
    assert cp.class_needs("R") == {"red": 1}
    assert cp.class_needs("RB") == {"red": 1, "blue": 1}
    assert cp.class_needs("BB") == {"blue": 2}
    assert cp.class_needs("RR_TOP_R") == {"red": 2, "top": 1}
    assert cp.class_needs("BB_TOP_MIXED_RED_POS_X") == {"blue": 2, "top": 1}


def test_achievable_classes_tracks_inventory():
    assert len(cp.achievable_classes(INV_FULL)) == 30
    part = cp.achievable_classes(INV_2R1B1T)
    assert len(part) == 23
    assert "BB" not in part and "BB_TOP_R" not in part
    assert "RR_TOP_R" in part and "BR_TOP_MIXED_RED_POS_X" in part


def test_coverage_has_no_false_positive():
    """回归：S12/S13 的 maps_to 里写着 BB，但只有 1 个蓝块时 BB 摆不出来，
    不能被算成'已覆盖'。"""
    cov = cp.class_coverage(INV_2R1B1T)
    assert cov["BB"] is None, cov["BB"]
    assert cov["BB_TOP_R"] is None
    missing = [k for k, v in cov.items() if not v]
    assert len(missing) == 7, missing
    assert cov["RR"] in ("S04", "S12", "S13")
    assert cov["BR_TOP_R"] in ("S10", "S09", "S08", "S11")


def test_coverage_full_inventory():
    cov = cp.class_coverage(INV_FULL)
    assert all(cov.values()), [k for k, v in cov.items() if not v]


def test_parse_inventory():
    assert cp.parse_inventory("red=2,blue=1,top=1") == INV_2R1B1T
    try:
        cp.parse_inventory("green=1")
    except SystemExit as exc:
        assert "red/blue/top" in str(exc)
    else:
        raise AssertionError("非法 key 必须报错")


# --------------------------------------------------------------------------- #
def test_emit_yaml_roundtrip():
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "scenarios.yaml"
        cp.emit_scenarios_yaml(p)
        data = yaml.safe_load(p.read_text(encoding="utf-8"))
        assert data["total_budget"] == 2250
        assert len(data["scenarios"]) == 15
        assert data["view_grid"]["n_cells"] == 15
        assert [s["sid"] for s in data["scenarios"]] == [s[0] for s in EXPECTED_BUDGETS]
        for s in data["scenarios"]:
            assert s["per_view_target"] * 15 >= s["budget"]


# --------------------------------------------------------------------------- #
def main() -> int:
    cases = [(n, f) for n, f in sorted(globals().items())
             if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in cases:
        try:
            fn()
            print(f"  PASS  {name}")
        except AssertionError as exc:
            failed += 1
            print(f"  FAIL  {name}\n         {exc}")
        except Exception as exc:  # noqa: BLE001
            failed += 1
            print(f"  ERROR {name}: {type(exc).__name__}: {exc}")
    print(f"\n{len(cases) - failed}/{len(cases)} 通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
