#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""批次体检：这批照片能不能用来训练

判据全部来自实际翻车经验，不是拍脑袋：

1. **物体占画面高度比**（主判据）
   太小（<0.30）→ 有效像素太少，角点定位误差被放大
   太大（>0.80）→ 四边被裁，角点跑出画面（实测翻车批次 85%~96%）
   目标 0.45~0.70

2. **底边被裁**
   单块塔的底面 4 个角点在画面外 → 8 点标注做不了、位姿解不出来。
   这是最硬的一条：底角没了这张就废了。

3. **颜色串场**
   "单红"批次里检出大片蓝 → 场景不干净，模型会学到"画面里永远有另一个块"。

4. **深度有效率 / 距离**
   有效率 <30% → 反光或太远；中位深度不在该场景的推荐区间 → 机位错。

用法：
    python3 inspect_batch.py r8/raw/sessions/S01_R_001
    python3 inspect_batch.py --all                 # 扫全部 session
    python3 inspect_batch.py --all --json          # 给程序读

退出码：有 FAIL 返 1（可以直接挂在采集流程后面当闸门）。
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

# --------------------------------------------------------------------------- #
# 判据阈值（改这里就是改验收标准）
# --------------------------------------------------------------------------- #
HEIGHT_RATIO_MIN = 0.30      # 物体高度占画面比下限
HEIGHT_RATIO_MAX = 0.80      # 上限；超过基本意味着被裁
HEIGHT_RATIO_GOOD = (0.45, 0.70)
BOTTOM_CLIP_MAX = 0.20       # 底边被裁的帧占比上限
TOP_CLIP_MAX = 0.35
SIDE_CLIP_MAX = 0.35
VALID_DEPTH_MIN = 0.30
COLOR_CROSSTALK_MAX = 0.30   # a-color 批次里另一种颜色出现的帧占比上限

#: 各场景推荐中位深度区间（mm），对应 sop_collection.md 的距离表
DISTANCE_HINT = {
    "S01": (500, 800), "S02": (500, 800), "S03": (400, 600),
    "S04": (900, 1300), "S05": (900, 1300), "S06": (900, 1300), "S07": (900, 1300),
    "S08": (1100, 1500), "S09": (1100, 1500), "S10": (1100, 1500), "S11": (1100, 1500),
}

_H = np.ones((5, 5), np.uint8)


def color_masks(bgr: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """返回 (红掩膜, 蓝掩膜)。HSV 阈值对室内白光下的 350 方块够用。"""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    red = cv2.inRange(hsv, (0, 90, 60), (10, 255, 255)) | \
        cv2.inRange(hsv, (170, 90, 60), (180, 255, 255))
    blue = cv2.inRange(hsv, (100, 90, 60), (130, 255, 255))
    return (cv2.morphologyEx(red, cv2.MORPH_OPEN, _H),
            cv2.morphologyEx(blue, cv2.MORPH_OPEN, _H))


def _bbox(mask: np.ndarray, min_px: int = 2000) -> Optional[Tuple[int, int, int, int]]:
    ys, xs = np.where(mask > 0)
    if xs.size < min_px:
        return None
    return int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max())


# --------------------------------------------------------------------------- #
@dataclass
class FrameStats:
    name: str
    has_red: bool = False
    has_blue: bool = False
    height_ratio: float = 0.0        # 最大色块高度 / 画面高
    touch_top: bool = False
    touch_bottom: bool = False
    touch_side: bool = False
    depth_median_mm: float = 0.0
    depth_valid: float = 0.0


def measure(bgr: np.ndarray, depth_mm: Optional[np.ndarray], name: str = "") -> FrameStats:
    """单张图的度量。纯函数，不读盘，方便单测。"""
    H, W = bgr.shape[:2]
    st = FrameStats(name=name)
    mr, mb = color_masks(bgr)
    st.has_red = _bbox(mr) is not None
    st.has_blue = _bbox(mb) is not None

    best = None
    for m in (mr, mb):
        bb = _bbox(m)
        if bb and (best is None or (bb[3] - bb[2]) > (best[3] - best[2])):
            best = bb
    if best:
        x0, x1, y0, y1 = best
        st.height_ratio = (y1 - y0) / float(H)
        st.touch_top = y0 <= 3
        st.touch_bottom = y1 >= H - 4
        st.touch_side = x0 <= 3 or x1 >= W - 4

    if depth_mm is not None:
        v = depth_mm[depth_mm > 0]
        if v.size:
            st.depth_median_mm = float(np.median(v))
            st.depth_valid = float(v.size) / float(depth_mm.size)
    return st


# --------------------------------------------------------------------------- #
@dataclass
class Verdict:
    frame: FrameStats
    problems: List[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.problems


@dataclass
class BatchReport:
    session: str
    frames: int = 0
    detected: int = 0
    mean_height_ratio: float = 0.0
    bottom_clip: float = 0.0
    top_clip: float = 0.0
    side_clip: float = 0.0
    crosstalk: float = 0.0
    depth_median_mm: float = 0.0
    depth_valid: float = 0.0
    verdicts: List[str] = field(default_factory=list)   # FAIL 原因
    warns: List[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.verdicts


def assess(session: str, stats: Sequence[FrameStats], scenario_sid: str = "") -> BatchReport:
    """把一批的逐帧度量汇总成结论。纯函数，单测直接喂结构体。"""
    rep = BatchReport(session=session, frames=len(stats))
    if not stats:
        rep.verdicts.append("没有可用帧")
        return rep

    hits = [s for s in stats if s.height_ratio > 0]
    rep.detected = len(hits)
    if not hits:
        rep.verdicts.append("一张都没检测到红/蓝方块（场景是空的？还是颜色/光照不对？）")
        return rep

    n = float(len(hits))
    rep.mean_height_ratio = sum(s.height_ratio for s in hits) / n
    rep.bottom_clip = sum(1 for s in hits if s.touch_bottom) / n
    rep.top_clip = sum(1 for s in hits if s.touch_top) / n
    rep.side_clip = sum(1 for s in hits if s.touch_side) / n
    rep.depth_median_mm = float(np.median([s.depth_median_mm for s in hits]))
    rep.depth_valid = float(np.median([s.depth_valid for s in hits]))

    lo, hi = HEIGHT_RATIO_GOOD
    if rep.mean_height_ratio > HEIGHT_RATIO_MAX:
        # 视高与距离成正比：想从 92% 降到 60%，距离要乘 92/60 ≈ 1.53
        factor = rep.mean_height_ratio / 0.60
        rep.verdicts.append(
            f"物体占画面 {rep.mean_height_ratio:.0%}（>{HEIGHT_RATIO_MAX:.0%}）：相机太近，四边被裁。"
            f"**后退约 {factor:.1f} 倍距离**（现在 1.0 m 就退到 {factor:.1f} m），"
            f"让物体占 {lo:.0%}~{hi:.0%}")
    elif rep.mean_height_ratio < HEIGHT_RATIO_MIN:
        rep.verdicts.append(
            f"物体占画面 {rep.mean_height_ratio:.0%}（<{HEIGHT_RATIO_MIN:.0%}）：太远，角点定位误差会被放大")

    if rep.bottom_clip > BOTTOM_CLIP_MAX:
        rep.verdicts.append(
            f"{rep.bottom_clip:.0%} 的帧底部被裁：底面 4 个角点不在画面里，"
            f"8 点标注和位姿都不可解 —— 这条最硬，必须重拍。"
            f"做法：后退 + 相机略抬高，让「塔底与桌面的接缝」整条进画面")
    if rep.top_clip > TOP_CLIP_MAX:
        rep.warns.append(f"{rep.top_clip:.0%} 的帧顶部被裁（塔顶看不见）")
    if rep.side_clip > SIDE_CLIP_MAX:
        rep.warns.append(f"{rep.side_clip:.0%} 的帧左右被裁")

    if rep.depth_valid < VALID_DEPTH_MIN:
        rep.verdicts.append(
            f"深度有效率 {rep.depth_valid:.0%}（<{VALID_DEPTH_MIN:.0%}）：反光、太远或背景>2.5m 无回波")

    rng = DISTANCE_HINT.get(scenario_sid)
    if rng and not (rng[0] * 0.8 <= rep.depth_median_mm <= rng[1] * 1.25):
        rep.warns.append(
            f"中位深度 {rep.depth_median_mm:.0f} mm 不在 {scenario_sid} 推荐区间 "
            f"{rng[0]}~{rng[1]} mm")

    # 颜色串场：知道该场景只有一个颜色时才好判
    if scenario_sid in ("S01", "S02"):
        want_red = scenario_sid == "S01"
        other = sum(1 for s in hits if (s.has_blue if want_red else s.has_red)) / n
        rep.crosstalk = other
        if other > COLOR_CROSSTALK_MAX:
            rep.verdicts.append(
                f"{other:.0%} 的帧里出现了另一种颜色的块：单色场景不干净，"
                f"把另一个块移出画面或换背景")
    return rep


def frame_problems(st: FrameStats) -> List[str]:
    """单帧是否废（用于挑帧，判据比批次级更严：不接受任何底裁）。"""
    out: List[str] = []
    if st.height_ratio > HEIGHT_RATIO_MAX:
        out.append(f"占屏高 {st.height_ratio:.0%}>80%")
    elif st.height_ratio and st.height_ratio < HEIGHT_RATIO_MIN:
        out.append(f"占屏高 {st.height_ratio:.0%}<30%")
    if st.touch_bottom:
        out.append("底角被裁")
    return out


def quarantine(session: Path, dry: bool = False, step: int = 1) -> Tuple[int, int]:
    """把废帧移到 <session>/_bad/（rgb+depth 成对移动）。

    为什么不直接判整批重拍：一批里通常只有 30~50% 的帧底角被裁，
    剩下的现在就能标注。删掉整批是把好数据一起扔了。
    """
    rgb_dir, depth_dir = session / "rgb", session / "depth"
    if not rgb_dir.is_dir():
        return 0, 0
    bad_dir = session / "_bad" / "rgb"
    bad_depth = session / "_bad" / "depth"
    files = sorted(rgb_dir.glob("*.png"))[::step]
    moved = kept = 0
    for p in files:
        bgr = cv2.imread(str(p))
        if bgr is None:
            continue
        dp = depth_dir / p.name
        dep = cv2.imread(str(dp), cv2.IMREAD_UNCHANGED) if dp.is_file() else None
        if dep is not None and dep.shape[:2] != bgr.shape[:2]:
            dep = None
        probs = frame_problems(measure(bgr, dep, p.name))
        if not probs:
            kept += 1
            continue
        moved += 1
        if dry:
            continue
        bad_dir.mkdir(parents=True, exist_ok=True)
        bad_depth.mkdir(parents=True, exist_ok=True)
        p.rename(bad_dir / p.name)
        if dp.is_file():
            dp.rename(bad_depth / dp.name)
    return kept, moved


# --------------------------------------------------------------------------- #
def inspect_session(session: Path, step: int = 1, scenario_sid: str = "") -> BatchReport:
    rgb_dir, depth_dir = session / "rgb", session / "depth"
    if not rgb_dir.is_dir():
        return assess(session.name, [], scenario_sid)
    files = sorted(list(rgb_dir.glob("*.png"))[::step])
    stats: List[FrameStats] = []
    for p in files:
        bgr = cv2.imread(str(p))
        if bgr is None:
            continue
        dp = depth_dir / p.name
        dep = cv2.imread(str(dp), cv2.IMREAD_UNCHANGED) if dp.is_file() else None
        if dep is not None and (dep.shape[0] != bgr.shape[0] or dep.shape[1] != bgr.shape[1]):
            dep = None
        stats.append(measure(bgr, dep, p.name))
    return assess(session.name, stats, scenario_sid)


def _profile_map() -> Dict[str, str]:
    """塔结构 profile 名 -> 采集场景。复用 taxonomy 里的唯一定义，不在这里复制一份。"""
    try:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "taxonomy"))
        from capture_plan import _profile_to_scenario  # noqa: PLC0415

        return _profile_to_scenario()
    except Exception:  # noqa: BLE001
        return {}


_PROFILE_MAP: Optional[Dict[str, str]] = None


def _sid_of(session_dir: Path) -> str:
    """先看目录名（S04_RR_001），再看 manifest 的 tower_profile（老批次 R_001）。"""
    name = session_dir.name.upper()
    if name[:1] == "S" and name[1:3].isdigit():
        return name[:3]
    global _PROFILE_MAP
    if _PROFILE_MAP is None:
        _PROFILE_MAP = _profile_map()
    mf = session_dir / "manifest.json"
    if mf.is_file():
        try:
            prof = (json.loads(mf.read_text(encoding="utf-8")).get("tower_profile") or {}).get("name")
        except Exception:  # noqa: BLE001
            prof = None
        if prof and str(prof) in _PROFILE_MAP:
            return _PROFILE_MAP[str(prof)]
    return ""


def print_report(rep: BatchReport, verbose: bool = True) -> None:
    mark = "OK  " if rep.ok else "FAIL"
    print(f"[{mark}] {rep.session}  帧 {rep.frames}  检出 {rep.detected}  "
          f"占屏高 {rep.mean_height_ratio:.0%}  底裁 {rep.bottom_clip:.0%}  "
          f"深度 {rep.depth_median_mm:.0f}mm/{rep.depth_valid:.0%}")
    if not verbose:
        return
    for v in rep.verdicts:
        print(f"         ✗ {v}")
    for w in rep.warns:
        print(f"         ! {w}")


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="批次体检：这批照片能不能用")
    ap.add_argument("sessions", nargs="*", help="session 目录（可多个）")
    ap.add_argument("--all", action="store_true", help="扫 r8/raw/sessions 下全部")
    ap.add_argument("--root", default=str(Path(__file__).resolve().parents[1] / "raw" / "sessions"))
    ap.add_argument("--step", type=int, default=1, help="抽帧步长（大批次可用 5）")
    ap.add_argument("--json", action="store_true", help="输出 JSON")
    ap.add_argument("--quarantine", action="store_true",
                    help="把废帧移到 <session>/_bad/（保留没问题的帧）")
    ap.add_argument("--dry-run", action="store_true", help="配合 --quarantine 只统计不动文件")
    a = ap.parse_args(argv)

    targets: List[Path] = [Path(p).expanduser() for p in a.sessions]
    if a.all:
        root = Path(a.root).expanduser()
        targets += sorted(d for d in root.iterdir() if d.is_dir()) if root.is_dir() else []
    targets = [t for t in targets if t.is_dir()]
    if not targets:
        print(f"没有可检查的 session（根目录 {a.root}）", file=sys.stderr)
        return 2

    if a.quarantine:
        for t in targets:
            kept, moved = quarantine(t, dry=a.dry_run, step=a.step)
            verb = "可移出" if a.dry_run else "已移出"
            print(f"{t.name}: 可用 {kept} 张，{verb} {moved} 张"
                  f"（废帧在 {t.name}/_bad/，不删）")
        return 0

    reports = [inspect_session(t, a.step, _sid_of(t)) for t in targets]
    if a.json:
        print(json.dumps([{
            "session": r.session, "ok": r.ok, "frames": r.frames, "detected": r.detected,
            "height_ratio": round(r.mean_height_ratio, 3),
            "bottom_clip": round(r.bottom_clip, 3), "top_clip": round(r.top_clip, 3),
            "side_clip": round(r.side_clip, 3), "crosstalk": round(r.crosstalk, 3),
            "depth_median_mm": round(r.depth_median_mm, 1),
            "depth_valid": round(r.depth_valid, 3),
            "problems": r.verdicts, "warns": r.warns,
        } for r in reports], ensure_ascii=False, indent=2))
    else:
        for r in reports:
            print_report(r)
        bad = [r for r in reports if not r.ok]
        print(f"\n{len(reports) - len(bad)}/{len(reports)} 批可训练"
              + (f"；{len(bad)} 批需要重拍" if bad else ""))
    return 1 if any(not r.ok for r in reports) else 0


if __name__ == "__main__":
    sys.exit(main())
