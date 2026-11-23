#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tower_taxonomy 单测：把 30 个类名**逐字写死**在这里，防止代码和规范漂移。

类名是外部契约（数据集目录、profile 名、报告里的字符串都靠它），所以不能
"由代码自己生成再自己断言"，必须跟规范文本硬对硬比。

直接跑：python3 test_tower_taxonomy.py
"""

from __future__ import annotations

import tempfile
from pathlib import Path

import yaml

import tower_taxonomy as tt

#: 规范里逐字点明的 30 个类名（顺序：单层 -> 双层 -> 三层按底部组合）
EXPECTED_NAMES = [
    "R", "B",
    "RR", "RB", "BR", "BB",
    # 三层：4 种底部组合 × 6 种塔顶
    "RR_TOP_R", "RR_TOP_B",
    "RR_TOP_MIXED_RED_POS_X", "RR_TOP_MIXED_RED_NEG_X",
    "RR_TOP_MIXED_RED_POS_Y", "RR_TOP_MIXED_RED_NEG_Y",
    "RB_TOP_R", "RB_TOP_B",
    "RB_TOP_MIXED_RED_POS_X", "RB_TOP_MIXED_RED_NEG_X",
    "RB_TOP_MIXED_RED_POS_Y", "RB_TOP_MIXED_RED_NEG_Y",
    "BR_TOP_R", "BR_TOP_B",
    "BR_TOP_MIXED_RED_POS_X", "BR_TOP_MIXED_RED_NEG_X",
    "BR_TOP_MIXED_RED_POS_Y", "BR_TOP_MIXED_RED_NEG_Y",
    "BB_TOP_R", "BB_TOP_B",
    "BB_TOP_MIXED_RED_POS_X", "BB_TOP_MIXED_RED_NEG_X",
    "BB_TOP_MIXED_RED_POS_Y", "BB_TOP_MIXED_RED_NEG_Y",
]


# --------------------------------------------------------------------------- #
def test_count_is_30():
    assert len(tt.TOWER_CLASSES) == 30, len(tt.TOWER_CLASSES)


def test_exact_names():
    got = list(tt.TOWER_CLASSES)
    assert got == EXPECTED_NAMES, (
        "类名与规范不一致\n多出：" + str([n for n in got if n not in EXPECTED_NAMES])
        + "\n缺少：" + str([n for n in EXPECTED_NAMES if n not in got])
        + f"\n顺序不同：{got}")


def test_grouping_2_4_24():
    assert len(tt.TOWER_CLASSES_BY_DEPTH[1]) == 2
    assert len(tt.TOWER_CLASSES_BY_DEPTH[2]) == 4
    assert len(tt.TOWER_CLASSES_BY_DEPTH[3]) == 24


def test_yolo_classes_and_kpt_shape():
    assert tt.YOLO_CLASSES == {0: "block350_red", 1: "block350_blue", 2: "top200"}
    assert tt.KPT_SHAPE == (8, 3)
    assert tt.EDGE_M["top200"] == 0.200


# --------------------------------------------------------------------------- #
def test_roundtrip_all():
    for name, tc in tt.TOWER_CLASSES.items():
        again = tt.compose_tower_class(tc.layers, tc.top_face, tc.mixed_red_axis)
        assert again.name == name, f"{name} -> {again.name}"
        assert tt.parse_tower_class(name).name == name


def test_parse_rejects_unknown_with_hint():
    try:
        tt.parse_tower_class("RR_TOP_MIXED")
    except KeyError as exc:
        assert "RR_TOP_MIXED_RED_POS_X" in str(exc), str(exc)
    else:
        raise AssertionError("拼错的类名必须报错")


def test_compose_constraints():
    def bad(*a, **k):
        try:
            tt.compose_tower_class(*a, **k)
        except ValueError:
            return True
        return False

    assert bad(["R", "R", "R"]), "3 个 350 不带塔顶必须报错"
    assert bad(["R"], tt.TOP_PURE_RED), "1 个 350 加塔顶必须报错（那是 2 层）"
    assert bad(["R", "B"], tt.TOP_MIXED), "混色朝上没给轴必须报错"
    assert bad(["R", "B"], tt.TOP_PURE_RED, "+X"), "纯色朝上给了轴必须报错"
    assert bad(["R"], None, "+X"), "无塔顶给了轴必须报错"
    assert bad(["R", "X"]), "非法颜色必须报错"
    assert tt.compose_tower_class(["B", "B"], tt.TOP_MIXED, "-Y").name == "BB_TOP_MIXED_RED_NEG_Y"


# --------------------------------------------------------------------------- #
def test_alignment_aligned():
    got = tt.classify_pair(2.0, -3.0, 0.5, 0.3)
    assert got["class"] == tt.ALIGNED and got["flags"] == []


def test_alignment_shift_and_yaw_together():
    """同时偏又歪：粗标签只给 MISALIGNED，但两个 flag 和数值都要保留。"""
    got = tt.classify_pair(25.0, 0.0, 3.5, 0.4)
    assert got["class"] == tt.MISALIGNED
    assert got["flags"] == [tt.FLAG_SHIFT_X_POS, tt.FLAG_YAW_POS], got["flags"]
    assert got["dx_mm"] == 25.0 and got["yaw_deg"] == 3.5
    assert "base_middle" not in str(got)   # 这个函数不该知道层对名字


def test_alignment_all_flags_present():
    got = tt.classify_pair(-20.0, 20.0, -4.0, 3.0)
    assert set(got["flags"]) == {tt.FLAG_SHIFT_X_NEG, tt.FLAG_SHIFT_Y_POS,
                                 tt.FLAG_YAW_NEG, tt.FLAG_TILTED}


def test_alignment_unknown_on_nan():
    got = tt.classify_pair(float("nan"), 0.0, 0.0, 0.0)
    assert got["class"] == tt.ALIGN_UNKNOWN and got["flags"] == []


def test_alignment_tolerance_is_configurable():
    loose = tt.AlignmentConfig(shift_tol_mm=40.0, yaw_tol_deg=10.0, tilt_tol_deg=10.0)
    assert tt.classify_pair(25.0, 0.0, 3.5, 0.4, loose)["class"] == tt.ALIGNED


# --------------------------------------------------------------------------- #
def test_build_observation_like_spec_example():
    """对应规范 section 五 的那个 JSON。"""
    obs = tt.build_observation(
        layers=("R", "B"), top_face=tt.TOP_PURE_RED,
        pairs={"base_middle": (25.0, 0.0, 1.0, 0.5)})
    assert obs["tower_class"] == "RB_TOP_R"
    assert obs["alignment"] == tt.MISALIGNED
    assert obs["alignment_flags"] == [tt.FLAG_SHIFT_X_POS]
    assert obs["base_middle_dx_mm"] == 25.0
    assert obs["base_middle_dy_mm"] == 0.0
    assert obs["top_present"] is True
    assert obs["top_up_face"] == tt.UP_FACE_RED
    assert obs["tower_state"] == tt.STATE_OK
    assert tt.FLAG_TOP_ABSENT not in obs["flags"]


def test_mixed_without_frame_anchor_is_flagged():
    """没有外部参考系时必须降级：不许输出 TOP_MIXED_RED_POS_X 这种假精度。"""
    obs = tt.build_observation(layers=("R", "R"), top_face=tt.TOP_MIXED,
                               mixed_red_axis="+X", tower_frame_source="UNKNOWN")
    assert tt.FLAG_TOP_FACE_UNKNOWN in obs["flags"]
    assert obs["top_up_face"] == tt.UP_FACE_MIXED
    assert obs["mixed_red_axis"] is None
    assert obs["tower_class"] is None, obs["tower_class"]
    assert obs["tower_state"] == tt.STATE_PARTIALLY_VISIBLE


def test_mixed_with_frame_anchor_gives_class():
    obs = tt.build_observation(layers=("B", "R"), top_face=tt.TOP_MIXED,
                               mixed_red_axis="-Y", tower_frame_source="TABLE_EDGE")
    assert obs["tower_class"] == "BR_TOP_MIXED_RED_NEG_Y"
    assert obs["mixed_red_axis"] == "-Y"
    assert tt.FLAG_TOP_FACE_UNKNOWN not in obs["flags"]


def test_two_layer_has_no_top():
    obs = tt.build_observation(layers=("B", "B"))
    assert obs["tower_class"] == "BB"
    assert obs["top_present"] is False
    assert obs["top_up_face"] == tt.UP_FACE_UNKNOWN
    assert tt.FLAG_TOP_ABSENT in obs["flags"]
    assert obs["alignment"] == tt.ALIGN_UNKNOWN    # 没给层对量测就不许编


def test_invalid_structure_state():
    obs = tt.build_observation(layers=("R", "R", "R"), top_face=tt.TOP_PURE_RED)
    assert obs["tower_state"] == tt.STATE_INVALID_STRUCTURE
    assert obs["tower_class"] is None and "error" in obs


def test_empty_and_unknown_states_skip_class():
    for st in (tt.STATE_EMPTY, tt.STATE_UNKNOWN):
        obs = tt.build_observation(layers=("R",), state=st)
        assert obs["tower_class"] is None


def test_multi_pair_alignment_flags_merge():
    obs = tt.build_observation(
        layers=("R", "B"), top_face=tt.TOP_PURE_BLUE,
        pairs={"base_middle": (1.0, 1.0, 0.2, 0.1),
               "middle_top": (0.0, 30.0, 0.0, 0.0)})
    assert obs["alignment"] == tt.MISALIGNED
    assert obs["alignment_flags"] == [tt.FLAG_SHIFT_Y_POS]
    assert obs["base_middle_dx_mm"] == 1.0
    assert obs["middle_top_dy_mm"] == 30.0


# --------------------------------------------------------------------------- #
def test_derive_layers_sorts_by_height():
    inst = [
        {"class": tt.BLOCK350_BLUE, "bottom_z_m": 0.350},   # 上层
        {"class": tt.BLOCK350_RED, "bottom_z_m": 0.0},      # 下层
        {"class": tt.TOP200, "bottom_z_m": 0.700},
    ]
    layers, has_top = tt.derive_layers(inst)
    assert layers == ("R", "B") and has_top is True


def test_derive_layers_rejects_impossible():
    def bad(inst):
        try:
            tt.derive_layers(inst)
        except ValueError:
            return True
        return False

    assert bad([{"class": tt.BLOCK350_RED}] * 3), "3 个 350 不可能"
    assert bad([{"class": tt.TOP200}, {"class": tt.TOP200}]), "两个 top200 不可能"


def test_derive_layers_end_to_end():
    inst = [{"class": tt.BLOCK350_BLUE, "bottom_z_m": 0.35},
            {"class": tt.BLOCK350_RED, "bottom_z_m": 0.0}]
    layers, has_top = tt.derive_layers(inst)
    obs = tt.build_observation(layers=layers)
    assert obs["tower_class"] == "RB" and has_top is False


# --------------------------------------------------------------------------- #
def test_emitted_files_match_module():
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "tower_classes.yaml"
        tt.emit_tower_classes_yaml(p)
        data = yaml.safe_load(p.read_text(encoding="utf-8"))
        assert data["n_classes"] == 30
        assert [c["name"] for c in data["classes"]] == EXPECTED_NAMES

        p2 = Path(td) / "profiles.yaml"
        tt.emit_profiles_yaml(p2)
        prof = yaml.safe_load(p2.read_text(encoding="utf-8"))["profiles"]
        assert len(prof) == 32, f"30 个结构 + _EMPTY + _OCCLUDED，实际 {len(prof)}"
        for name in EXPECTED_NAMES:
            assert name in prof, f"profile 缺 {name}"
            assert prof[name]["label"] == name
            assert prof[name]["prefix"], "prefix 不能为空"
            assert prof[name]["session"].endswith("_001")
        # profile 的 expected 必须能反解回同一个类
        for name, body in prof.items():
            if name.startswith("_"):
                continue
            exp = body["expected"]
            again = tt.compose_tower_class(exp["layers"], exp["top_face"],
                                           exp["mixed_red_axis"])
            assert again.name == name

        p3 = Path(td) / "cvat.json"
        tt.emit_cvat_labels_json(p3)
        labels = yaml.safe_load(p3.read_text(encoding="utf-8"))
        assert [lab["name"] for lab in labels] == ["block350_red", "block350_blue", "top200"]
        for lab in labels:
            assert lab["type"] == "skeleton"
            assert len(lab["sublabels"]) == 8
            assert [s["name"] for s in lab["sublabels"]] == tt.KPT_NAMES


# --------------------------------------------------------------------------- #
# 无 AprilTag 的参考系规则：没有可靠参考就不许输出方向
# --------------------------------------------------------------------------- #
def test_mixed_without_frame_degrades_to_unknown():
    o = tt.build_observation(("R", "B"), top_face=tt.TOP_MIXED,
                            mixed_red_axis="+X", tower_frame_source="UNKNOWN")
    assert o["tower_class"] is None
    assert o["tower_state"] == tt.STATE_PARTIALLY_VISIBLE
    assert tt.FLAG_TOP_FACE_UNKNOWN in o["flags"]
    assert o["mixed_red_axis"] is None
    assert o["direction_reliable"] is False


def test_mixed_with_table_edge_frame_is_reliable():
    o = tt.build_observation(("R", "B"), top_face=tt.TOP_MIXED,
                            mixed_red_axis="+X", tower_frame_source="TABLE_EDGE")
    assert o["tower_class"] == "RB_TOP_MIXED_RED_POS_X"
    assert o["direction_reliable"] is True
    assert tt.FLAG_TOP_FACE_UNKNOWN not in o["flags"]


def test_mixed_with_lidar_map_frame_is_reliable():
    """比赛阶段：雷达 map 坐标系 + 相机外参，同样能定方向。"""
    o = tt.build_observation(("R", "B"), top_face=tt.TOP_MIXED,
                            mixed_red_axis="-Y", tower_frame_source="MAP")
    assert o["tower_class"] == "RB_TOP_MIXED_RED_NEG_Y"
    assert o["direction_reliable"] is True


def test_mixed_with_jig_frame_is_reliable():
    o = tt.build_observation(("B", "R"), top_face=tt.TOP_MIXED,
                            mixed_red_axis="+Y", tower_frame_source="JIG")
    assert o["tower_class"] == "BR_TOP_MIXED_RED_POS_Y"


def test_mixed_missing_axis_is_unreliable_even_with_frame():
    o = tt.build_observation(("R", "B"), top_face=tt.TOP_MIXED,
                            mixed_red_axis=None, tower_frame_source="TABLE_EDGE")
    assert o["tower_class"] is None
    assert o["direction_reliable"] is False
    assert tt.FLAG_TOP_FACE_UNKNOWN in o["flags"]


def test_dropped_marker_source_alias_is_unknown():
    """MARKER 已废弃（R8 不用 AprilTag），旧数据读进来不能当可靠参考。"""
    o = tt.build_observation(("R", "B"), top_face=tt.TOP_MIXED,
                            mixed_red_axis="+X", tower_frame_source="MARKER")
    assert o["tower_frame_source"] == "UNKNOWN"
    assert o["tower_class"] is None
    assert o["direction_reliable"] is False


def test_non_mixed_tower_unaffected_by_frame():
    """方向只有混色塔顶才需要参考系；红红/红蓝这些不该被牵连。"""
    for src in ("UNKNOWN", "TABLE_EDGE", "MAP"):
        o = tt.build_observation(("R", "R"), top_face=None, tower_frame_source=src)
        assert o["tower_class"] == "RR", src
        assert tt.FLAG_TOP_FACE_UNKNOWN not in o["flags"], src
        o2 = tt.build_observation(("R", "B"), top_face=tt.TOP_PURE_RED,
                                 tower_frame_source=src)
        assert o2["tower_class"] == "RB_TOP_R", src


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
