#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""inspect_batch 单测：合成图，不依赖真实数据

判据阈值是**验收标准**，改错了会让废批次通过（或让好批次被毙），
所以每条判据都要有用例钉住。
"""

from __future__ import annotations

import numpy as np
import cv2

import inspect_batch as ib

W, H = 1280, 720


def _frame(rects, depth_mm=900, depth_valid=1.0) -> tuple:
    """画一帧：rects = [(x0,y0,x1,y1,(B,G,R))]，返回 (bgr, depth)。"""
    bgr = np.full((H, W, 3), 200, np.uint8)          # 浅灰背景
    for x0, y0, x1, y1, color in rects:
        cv2.rectangle(bgr, (x0, y0), (x1, y1), color, -1)
    depth = np.full((H, W), depth_mm, np.uint16)
    if depth_valid < 1.0:
        n = int(H * W * (1 - depth_valid))
        flat = depth.reshape(-1)
        flat[:n] = 0
    return bgr, depth


RED = (40, 40, 220)      # BGR
BLUE = (220, 60, 40)


def _block(frac_h: float, cx: float = 0.5, touch_bottom: bool = False) -> tuple:
    """一个占画面高度 frac_h 的方块框。"""
    h = int(H * frac_h)
    w = int(h * 0.9)
    x0 = int(W * cx - w / 2)
    y1 = H - 1 if touch_bottom else int(H * 0.85)
    y0 = y1 - h
    return (x0, max(0, y0), x0 + w, min(H - 1, y1), RED)


# --------------------------------------------------------------------------- #
def test_good_frame_passes():
    bgr, dep = _frame([_block(0.60)])
    rep = ib.assess("S01_R_001", [ib.measure(bgr, dep)], "S01")
    assert rep.ok, rep.verdicts
    assert 0.55 < rep.mean_height_ratio < 0.65


def test_too_close_is_rejected():
    """实测翻车批次就是这个形态：占屏高 90%、底边被裁。"""
    bgr, dep = _frame([_block(0.92, touch_bottom=True)])
    rep = ib.assess("X", [ib.measure(bgr, dep)], "S01")
    assert not rep.ok
    joined = " ".join(rep.verdicts)
    assert "太近" in joined or "被裁" in joined, joined
    assert any("底部" in v for v in rep.verdicts), rep.verdicts


def test_bottom_clip_alone_fails():
    """占屏高正常但底角跑出画面 —— 依然必须 FAIL（底角没了位姿不可解）。"""
    bgr, dep = _frame([_block(0.60, touch_bottom=True)])
    rep = ib.assess("X", [ib.measure(bgr, dep)], "S04")
    assert not rep.ok
    assert any("底部" in v for v in rep.verdicts), rep.verdicts


def test_too_far_is_rejected():
    bgr, dep = _frame([_block(0.18)])
    rep = ib.assess("X", [ib.measure(bgr, dep)], "S01")
    assert not rep.ok
    assert any("太远" in v for v in rep.verdicts), rep.verdicts


def test_no_object_at_all():
    bgr, dep = _frame([])
    rep = ib.assess("X", [ib.measure(bgr, dep)], "S15")
    assert not rep.ok
    assert any("没检测到" in v for v in rep.verdicts)


def test_color_crosstalk_in_single_color_scene():
    """'单红'批次里另一个块也在画面里 → 场景不干净。"""
    frames = []
    for i in range(10):
        x0 = 60 + i * 20
        bgr, dep = _frame([_block(0.55, cx=0.35),
                           (x0, 400, x0 + 380, 690, BLUE)])
        frames.append(ib.measure(bgr, dep))
    rep = ib.assess("S01_R_001", frames, "S01")
    assert not rep.ok
    assert any("另一种颜色" in v for v in rep.verdicts), rep.verdicts
    assert rep.crosstalk >= 0.9


def test_crosstalk_not_judged_for_multicolor_scenes():
    """两层/三层场景里两种颜色本来就都在，不该报串场。"""
    frames = []
    for _ in range(10):
        bgr, dep = _frame([_block(0.55, cx=0.35), (700, 300, 1100, 690, BLUE)])
        frames.append(ib.measure(bgr, dep))
    rep = ib.assess("S05_RB_001", frames, "S05")
    assert rep.crosstalk == 0.0
    assert not any("另一种颜色" in v for v in rep.verdicts)


def test_low_valid_depth_fails():
    bgr, dep = _frame([_block(0.60)], depth_valid=0.12)
    rep = ib.assess("X", [ib.measure(bgr, dep)], "S04")
    assert not rep.ok
    assert any("深度有效率" in v for v in rep.verdicts), rep.verdicts


def test_distance_warn_only():
    """距离偏了是 warn 不是 FAIL —— 同一批里远近有点分布是好事。"""
    bgr, dep = _frame([_block(0.50)], depth_mm=500)
    rep = ib.assess("S09_RB_TOP_001", [ib.measure(bgr, dep)], "S09")
    assert rep.ok, rep.verdicts
    assert any("推荐区间" in w for w in rep.warns), rep.warns


def test_depth_missing_still_measures():
    bgr, _ = _frame([_block(0.60)])
    st = ib.measure(bgr, None)
    assert st.height_ratio > 0.55 and st.depth_median_mm == 0.0


def test_size_mismatched_depth_ignored_by_caller():
    """尺寸对不上时调用方丢深度；这里直接测 measure 不接受坏形状不崩。"""
    bgr, dep = _frame([_block(0.60)])
    st = ib.measure(bgr, dep[:360, :640])
    assert st.depth_median_mm == 900.0


def test_empty_batch():
    rep = ib.assess("empty", [])
    assert not rep.ok and "没有可用帧" in rep.verdicts[0]


def test_sid_parsing(tmp_path=None):
    import tempfile, json
    from pathlib import Path
    assert ib._sid_of(Path("S01_R_001")) == "S01"
    assert ib._sid_of(Path("S13_MISALIGNED_002")) == "S13"
    assert ib._sid_of(Path("R_001")) == ""          # 没 manifest 也没 SID
    with tempfile.TemporaryDirectory() as td:
        d = Path(td) / "R_001"
        d.mkdir()
        (d / "manifest.json").write_text(json.dumps({"tower_profile": {"name": "R"}}),
                                         encoding="utf-8")
        assert ib._sid_of(d) == "S01"                # 老批次靠 profile 反推
        d2 = Path(td) / "RR_TOP_R_001"
        d2.mkdir()
        (d2 / "manifest.json").write_text(json.dumps({"tower_profile": {"name": "RR_TOP_R"}}),
                                          encoding="utf-8")
        assert ib._sid_of(d2) == "S08"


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
