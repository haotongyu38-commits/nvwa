#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""capture_rgbd 纯逻辑单测（不连相机、不需要 rclpy）

`capture_rgbd.py` 把 rclpy 的 import 放在 Collector 内部，所以模块本身可以离线导入。
这里只测"参数/场景解析"这些纯函数——它们最容易出错，而且出错的表现是**默默拍错目录**，
等发现时几十批数据已经混在一起了。

直接跑：python3 test_capture_args.py
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import capture_rgbd as cap

DATA = cap.load_scenarios()
ROWS = cap._scenario_rows(DATA)


def _ns(**kw) -> argparse.Namespace:
    base = dict(session="", prefix="", label="", view=None, count=0)
    base.update(kw)
    return argparse.Namespace(**base)


# --------------------------------------------------------------------------- #
def test_scenarios_loaded():
    assert DATA, "scenarios.yaml 缺失或为空；先跑 python3 ../taxonomy/capture_plan.py --emit"
    assert len(DATA["scenarios"]) == 15, len(DATA["scenarios"])
    assert DATA["total_budget"] == 2250      # 15 场景 × 150 张有效帧


def test_rows_accept_sid_and_key():
    assert ROWS["S04"] is ROWS["RR"]
    assert ROWS["s04".upper()]["title"] == "红红 RR" or ROWS["S04"]["title"] == "红红 RR"


def test_apply_scenario_sets_naming():
    a = _ns(scenario="S04")
    cap.apply_scenario(a, DATA)
    assert a.session == "S04_RR_001"
    assert a.prefix == "s04_rr_"
    assert a.label == "S04_RR", a.label        # 不带 _001
    info = a.scenario_info
    assert info["sid"] == "S04" and info["key"] == "RR"
    assert info["budget"] == 150 and info["per_view_target"] == 10
    assert info["view"] == {"mode": "roam"}      # 不给 --view 就是一次连拍走位


def test_apply_scenario_keeps_cli_overrides():
    a = _ns(scenario="S13", session="my_own", prefix="custom_")
    cap.apply_scenario(a, DATA)
    assert a.session == "my_own"          # 命令行优先
    assert a.prefix == "custom_"
    assert a.label == "S13_MISALIGNED"    # label 没被覆盖
    assert a.scenario_info["sid"] == "S13"


def test_apply_scenario_accepts_key_alias():
    a = _ns(scenario="rr_top")
    cap.apply_scenario(a, DATA)
    assert a.session.startswith("S08_RR_TOP")
    assert a.label == "S08_RR_TOP"
    assert len(a.scenario_info["maps_to"]) == 6


def test_unknown_scenario_exits_with_hint():
    a = _ns(scenario="RR_TOPX")
    try:
        cap.apply_scenario(a, DATA)
    except SystemExit as exc:
        assert "RR_TOP" in str(exc), str(exc)
    else:
        raise AssertionError("未知场景必须退出")


def test_view_parsing():
    assert cap.parse_view("left30:low", DATA) == {"yaw": "left30", "pitch": "low"}
    assert cap.parse_view("front", DATA) == {"yaw": "front"}
    assert cap.parse_view("RIGHT60:HIGH", DATA) == {"yaw": "right60", "pitch": "high"}
    # 斜杠也接受，避免手滑
    assert cap.parse_view("left60/low", DATA) == {"yaw": "left60", "pitch": "low"}


def test_view_rejects_unknown_axis():
    for bad in ("north:low", "front:ceiling"):
        try:
            cap.parse_view(bad, DATA)
        except SystemExit as exc:
            assert "不认识" in str(exc), str(exc)
        else:
            raise AssertionError(f"{bad} 必须被拒绝")


def test_roam_mode_defaults_count_to_budget():
    """--scenario 不写 --count 时按场景预算（150 张有效帧）连拍。"""
    a = _ns(scenario="S05", count=0)
    cap.apply_scenario(a, DATA)
    assert a.count == 150, a.count


def test_explicit_count_is_kept():
    a = _ns(scenario="S05", count=50)
    cap.apply_scenario(a, DATA)
    assert a.count == 50


def test_scenario_info_records_view():
    a = _ns(scenario="S03", view="left30:low")
    cap.apply_scenario(a, DATA)
    assert a.scenario_info["view"] == {"yaw": "left30", "pitch": "low"}
    assert a.scenario_info["sid"] == "S03"


def test_all_15_scenarios_apply_cleanly():
    """逐个走一遍，确保没有哪个场景的 yaml 字段缺失导致 KeyError。"""
    for sid in sorted(s["sid"] for s in DATA["scenarios"]):
        a = _ns(scenario=sid, view="front:mid")
        cap.apply_scenario(a, DATA)
        assert a.session, f"{sid} 没有 session"
        assert a.prefix, f"{sid} 没有 prefix"
        assert a.label, f"{sid} 没有 label"
        assert isinstance(a.scenario_info["maps_to"], list)


def test_print_scenarios_does_not_crash():
    cap.print_scenarios(DATA)
    cap.print_scenarios({})        # 文件缺失时的提示路径


# --------------------------------------------------------------------------- #
# 预览里的构图告警：这是"太近"唯一能在拍摄当下被发现的地方
# --------------------------------------------------------------------------- #
def _frame_with_block(frac_h: float, touch_bottom: bool = False):
    import cv2, numpy as np
    img = np.full((720, 1280, 3), 200, np.uint8)
    h = int(720 * frac_h)
    w = int(h * 0.9)
    x0 = 640 - w // 2
    y1 = 719 if touch_bottom else int(720 * 0.85)
    cv2.rectangle(img, (x0, y1 - h), (x0 + w, y1), (40, 40, 220), -1)
    return img


def _has_color(img, bgr) -> bool:
    import numpy as np
    return bool(np.any(np.all(img == np.array(bgr, np.uint8), axis=-1)))


def test_guide_flags_too_close():
    import cv2
    img = _frame_with_block(0.92)
    cap._draw_framing_guide(img, cv2)
    assert _has_color(img, (0, 0, 255)), "占屏 92% 必须出红色告警"


def test_guide_flags_bottom_cut():
    import cv2
    img = _frame_with_block(0.55, touch_bottom=True)
    cap._draw_framing_guide(img, cv2)
    assert _has_color(img, (0, 0, 255)), "底角出画必须出红色告警"


def test_guide_ok_is_green():
    import cv2
    img = _frame_with_block(0.58)
    cap._draw_framing_guide(img, cv2)
    assert _has_color(img, (0, 220, 0)), "占屏 58% 应该是绿色 OK"


def test_guide_noop_without_object():
    import cv2, numpy as np
    img = np.full((720, 1280, 3), 200, np.uint8)
    before = img.copy()
    cap._draw_framing_guide(img, cv2)
    assert np.array_equal(img, before), "画面里没方块就不该画任何东西"


# --------------------------------------------------------------------------- #
# 落盘门控：不合格的帧不能存
# --------------------------------------------------------------------------- #
def _img_with(rects):
    import numpy as np
    img = np.full((720, 1280, 3), 200, np.uint8)
    for x0, y0, x1, y1, color in rects:
        img[y0:y1, x0:x1] = color
    return img


def _block_rect(frac_h, cx=0.5, bottom_frac=0.85, color=(40, 40, 220)):
    h = int(720 * frac_h)
    w = int(h * 0.9)
    x0 = int(1280 * cx - w / 2)
    y1 = int(720 * bottom_frac)
    return (x0, y1 - h, x0 + w, y1, color)


RED = (40, 40, 220)
BLUE = (220, 60, 40)


def test_gate_accepts_good_framing():
    gate = cap.GateConfig()
    ok, why, ratio = cap.frame_gate(_img_with([_block_rect(0.58)]), gate)
    assert ok, why
    assert 0.55 < ratio < 0.62


def test_gate_rejects_too_close():
    ok, why, _ = cap.frame_gate(_img_with([_block_rect(0.92, bottom_frac=0.99)]),
                                cap.GateConfig())
    assert not ok and "太近" in why, why


def test_gate_rejects_too_far():
    ok, why, _ = cap.frame_gate(_img_with([_block_rect(0.15)]), cap.GateConfig())
    assert not ok and "太远" in why, why


def test_gate_rejects_bottom_cut():
    ok, why, _ = cap.frame_gate(_img_with([_block_rect(0.55, bottom_frac=1.0)]),
                                cap.GateConfig())
    assert not ok and "底角出画" in why, why


def test_gate_rejects_empty_scene():
    ok, why, _ = cap.frame_gate(_img_with([]), cap.GateConfig())
    assert not ok and "没找到" in why, why


def test_gate_allows_empty_when_not_required():
    gate = cap.GateConfig()
    gate.require_detect = False
    ok, _, _ = cap.frame_gate(_img_with([]), gate)
    assert ok


def test_gate_ignores_background_red_object():
    """背景里另一个红物体不能把外框撑大 —— 否则占屏永远 100%，门控永远不放行。"""
    img = _img_with([_block_rect(0.55, cx=0.35),
                     (1050, 380, 1250, 700, RED)])       # 右边远处一个红盒子
    ok, why, ratio = cap.frame_gate(img, cap.GateConfig())
    assert ok, why
    assert ratio < 0.70, ratio


def test_object_bbox_merges_stacked_layers():
    """两层塔：上下两个色块必须合成一个外框。"""
    import numpy as np, cv2
    mask = np.zeros((720, 1280), np.uint8)
    mask[200:420, 500:800] = 255              # 上块
    mask[430:660, 490:810] = 255              # 下块
    bb = cap._object_bbox(mask)
    assert bb is not None
    assert bb[1] < 210 and bb[3] > 650, bb
    assert bb[3] - bb[1] > 430, bb


def test_object_bbox_single_component():
    import numpy as np
    mask = np.zeros((720, 1280), np.uint8)
    mask[300:600, 600:900] = 255
    assert cap._object_bbox(mask) == (600, 300, 900, 600)


def test_build_gate_scenario_adjustments():
    def g(sid, mode="auto"):
        return cap.build_gate(type("A", (), {"quality_gate": mode,
                                             "scenario_info": {"sid": sid}})())
    assert g("S15").enabled is False                  # 空场景不要求有块
    assert g("S14").min_ratio == 0.20                 # 遮挡：可见高度天然偏小
    assert g("S03").min_ratio == 0.30                 # 塔顶只有一半是纯色
    assert g("S04").min_ratio == 0.40
    assert g("S04", "off").enabled is False
    # S15 是"桌上没有塔"的负样本，强制 on 也没法满足"必须看到块"，仍应关闭
    assert g("S15", "on").enabled is False


# --------------------------------------------------------------------------- #
# 参考系记录：不用 AprilTag，参考系来源必须显式写下来
# --------------------------------------------------------------------------- #
def _ref(view=None, frame="table_edge", yaw=None, **_kw):
    a = type("A", (), {"view": view, "ref_frame": frame, "ref_yaw_deg": yaw,
                       "camera_height": _kw.get("h"), "standoff": _kw.get("s"),
                       "map_pose": _kw.get("mp")})()
    return cap.build_reference(a)


def test_reference_yaw_from_view_key():
    assert _ref({"yaw": "left30"})["yaw_deg"] == 30.0
    assert _ref({"yaw": "right60"})["yaw_deg"] == -60.0
    assert _ref({"yaw": "front"})["yaw_deg"] == 0.0


def test_reference_explicit_yaw_wins():
    assert _ref({"yaw": "left30"}, yaw=12.5)["yaw_deg"] == 12.5


def test_reference_roam_has_no_yaw():
    r = _ref({"mode": "roam"})
    assert r["yaw_deg"] is None and r["yaw_key"] is None


def test_reference_frame_is_upper_and_session_level():
    r = _ref({"mode": "roam"}, frame="map", h=0.55, s=1.2, mp="2.35,1.02,90")
    assert r["ref_frame"] == "MAP"
    assert r["height_m"] == 0.55 and r["standoff_m"] == 1.2
    assert r["map_pose"] == "2.35,1.02,90"
    assert r["granularity"] == "session"      # 手持走位没有逐帧位姿，别当逐帧真值


def test_reference_unknown_means_no_direction():
    assert _ref(frame="unknown")["ref_frame"] == "UNKNOWN"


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
    sys.exit(main())
