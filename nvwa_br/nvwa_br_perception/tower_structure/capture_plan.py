#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R8 采集计划：15 个采集场景 × 150 张 = 2,250 张有效帧

**三个概念必须分清**（这是最容易混的一层）：

| 概念 | 数量 | 用途 |
| --- | --- | --- |
| YOLO 训练类别 | 3 | CVAT 标注、训练目标（`block350_red` / `block350_blue` / `top200`）|
| **采集场景** | **15** | **采集批次管理**：今天该拍什么、还差多少 |
| 塔结构类别 | 30 | 最终输出、评测（实例+颜色顺序+塔顶朝上面组合出来）|

采集场景**不等于**塔结构类别，两个方向都对不上：

* 场景 3「单塔顶 TOP」在 30 类里**不存在** —— top200 单独摆在桌上，
  按塔结构判是 `INVALID_STRUCTURE`。它存在的唯一理由是**教模型认识塔顶实例**
  （8 个角点、四个侧面半红半蓝的长相），塔结构那套分类根本用不上它。
* 场景 12/13/14/15（整齐 / 错位 / 遮挡 / 空场景）是**跨结构**的：
  同一批里可以有 RR、RB、带塔顶的三层塔，它们的作用是覆盖"对齐、遮挡、负样本"
  这些**与结构正交**的维度。

所以：**采集按 15 个场景分批发，标注成 1 个混合数据集，输出按 30 类算。**

机位：5 个偏航 × 3 个俯仰 = **15 个格子**，每个格子拍到 `ceil(预算/15)` 张。
逐格记数，不然"150 张"很可能全拍在正前方一个角度上——那批数据对产线没用。

俯仰档特别重要：

* `high`（俯视、能看到塔顶面）是**唯一**能观测塔顶朝上面的机位。
  一个场景如果没拍 `high`，它的 `TOP_*` 细分就永远没法验收。
* `low`（低机位）是产生 `v≤5` 样本的地方 —— 首版要求 ≥25% 样本可见点 ≤5，
  全靠 low 档凑。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from tower_taxonomy import (  # noqa: E402  (同目录模块)
    BLOCK350_BLUE, BLOCK350_RED, TOP200, TOWER_CLASSES,
)

# --------------------------------------------------------------------------- #
# 机位网格：5 偏航 × 3 俯仰
# --------------------------------------------------------------------------- #
#: (键, 中文, 偏航角度)。偏航是**相机相对塔**转过的角度：左=负，右=正，正视=0
YAW_VIEWS: Tuple[Tuple[str, str, int], ...] = (
    ("front", "正对", 0),
    ("left30", "左 30°", -30),
    ("right30", "右 30°", 30),
    ("left60", "左 60°", -60),
    ("right60", "右 60°", 60),
)

#: (键, 中文, 能否看到塔顶面)
PITCH_VIEWS: Tuple[Tuple[str, str, bool], ...] = (
    ("low", "低机位（接近桌面）", False),
    ("mid", "平视", False),
    ("high", "俯视（能看到塔顶面）", True),
)


def view_cells() -> List[Tuple[str, str]]:
    """全部 15 个机位格子 (yaw, pitch)。"""
    return [(y, p) for (y, _yl, _yd) in YAW_VIEWS for (p, _pl, _top) in PITCH_VIEWS]


def view_label(cell: Tuple[str, str]) -> str:
    yd = {k: (cn, deg) for k, cn, deg in YAW_VIEWS}
    pd = {k: cn for k, cn, _ in PITCH_VIEWS}
    return f"{yd[cell[0]][0]} / {pd[cell[1]]}"


# --------------------------------------------------------------------------- #
# 15 个采集场景
# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class Scenario:
    sid: str                      # 'S01'..'S15'
    key: str                      # 短键，--scenario 也接受
    title: str
    budget: int                   # 本场景计划张数
    instances: Tuple[str, ...]    # 期望出现的 YOLO 类（三个类别内的组合）
    maps_to: Tuple[str, ...]      # 对应哪些塔结构类别；空 = 不对应
    note: str = ""
    cross_cutting: bool = False   # 跨结构批次（同一批里结构不固定）

    @property
    def needs(self) -> Dict[str, int]:
        """这个场景**同时**需要几个什么颜色的块。

        从 instances 直接数，不手写 —— 手写迟早和 instances 对不上。
        例：RR_TOP 要 red=2, top=1；RB 要 red=1, blue=1。
        """
        out: Dict[str, int] = {"red": 0, "blue": 0, "top": 0}
        for cls_name in self.instances:
            if cls_name == BLOCK350_RED:
                out["red"] += 1
            elif cls_name == BLOCK350_BLUE:
                out["blue"] += 1
            elif cls_name == TOP200:
                out["top"] += 1
        return {k: v for k, v in out.items() if v}

    def missing(self, inventory: Dict[str, int]) -> Dict[str, int]:
        """库存不够时返回缺什么、缺几个；够就返回空 dict。"""
        return {k: n - inventory.get(k, 0)
                for k, n in self.needs.items() if n > inventory.get(k, 0)}

    def available(self, inventory: Dict[str, int]) -> bool:
        return not self.missing(inventory)

    @property
    def prefix(self) -> str:
        return f"{self.sid.lower()}_{self.key.lower()}_"

    @property
    def session_stem(self) -> str:
        return f"{self.sid}_{self.key}"

    def per_view_target(self) -> int:
        """每个机位格子的目标张数（向上取整，宁可多拍 1 张）。"""
        return max(1, math.ceil(self.budget / len(view_cells())))

    def as_dict(self) -> Dict[str, Any]:
        return {
            "sid": self.sid,
            "key": self.key,
            "title": self.title,
            "budget": self.budget,
            "per_view_target": self.per_view_target(),
            "instances": list(self.instances),
            "maps_to": list(self.maps_to),
            "cross_cutting": self.cross_cutting,
            "needs": self.needs,
            "prefix": self.prefix,
            "session_stem": self.session_stem,
            "session": f"{self.session_stem}_001",
            "note": self.note,
        }


def _top_classes(pair: str) -> Tuple[str, ...]:
    """'RR' -> 6 个 RR_TOP_* 类名。"""
    return tuple(n for n in TOWER_CLASSES if n.startswith(f"{pair}_TOP_"))


SCENARIOS: Tuple[Scenario, ...] = (
    Scenario("S01", "R", "单红 R", 150, (BLOCK350_RED,), ("R",),
             note="桌上只放一个红块，四边对齐基准十字；蓝块拿开"),
    Scenario("S02", "B", "单蓝 B", 150, (BLOCK350_BLUE,), ("B",),
             note="桌上只放一个蓝块，四边对齐基准十字；红块拿开"),
    Scenario("S03", "TOP", "单塔顶 TOP", 150, (TOP200,), (),
             note="只放一个塔顶（半红半蓝）。30 类里没有这种结构，"
                  "只为教模型认识塔顶实例；四个侧面都要拍到"),
    Scenario("S04", "RR", "红红 RR", 150, (BLOCK350_RED, BLOCK350_RED), ("RR",),
             note="下红上红，两层四边对齐"),
    Scenario("S05", "RB", "红蓝 RB", 150, (BLOCK350_RED, BLOCK350_BLUE), ("RB",),
             note="下红上蓝，两层四边对齐"),
    Scenario("S06", "BR", "蓝红 BR", 150, (BLOCK350_BLUE, BLOCK350_RED), ("BR",),
             note="下蓝上红，两层四边对齐"),
    Scenario("S07", "BB", "蓝蓝 BB", 150, (BLOCK350_BLUE, BLOCK350_BLUE), ("BB",),
             note="下蓝上蓝，两层四边对齐"),
    Scenario("S08", "RR_TOP", "RR + TOP", 150,
             (BLOCK350_RED, BLOCK350_RED, TOP200), _top_classes("RR"),
             note="下红上红 + 塔顶，塔顶方向对齐桌面 +X 箭头"),
    Scenario("S09", "RB_TOP", "RB + TOP", 150,
             (BLOCK350_RED, BLOCK350_BLUE, TOP200), _top_classes("RB"),
             note="下红上蓝 + 塔顶，塔顶方向对齐桌面 +X 箭头"),
    Scenario("S10", "BR_TOP", "BR + TOP", 150,
             (BLOCK350_BLUE, BLOCK350_RED, TOP200), _top_classes("BR"),
             note="下蓝上红 + 塔顶，塔顶方向对齐桌面 +X 箭头"),
    Scenario("S11", "BB_TOP", "BB + TOP", 150,
             (BLOCK350_BLUE, BLOCK350_BLUE, TOP200), _top_classes("BB"),
             note="下蓝上蓝 + 塔顶，塔顶方向对齐桌面 +X 箭头"),
    Scenario("S12", "ALIGNED", "方块整齐叠放", 150,
             (BLOCK350_RED, BLOCK350_RED), ("RR", "RB", "BR", "BB"),
             note="两层整齐对齐；红红/红蓝/蓝红/蓝蓝轮着摆，别只摆一种",
             cross_cutting=True),
    Scenario("S13", "MISALIGNED", "方块错位叠放", 150,
             (BLOCK350_RED, BLOCK350_BLUE), ("RR", "RB", "BR", "BB"),
             note="故意错位：偏移 5/15/30/60 mm、转角 2/5/10° 都要有",
             cross_cutting=True),
    Scenario("S14", "OCCLUDED", "遮挡、同色接缝不明显", 150,
             (BLOCK350_RED, BLOCK350_BLUE), (),
             note="手或纸板挡一部分；红挨红接缝要拍糊的、拍看不清的",
             cross_cutting=True),
    Scenario("S15", "EMPTY", "空场景、红蓝背景干扰", 150,
             (), (), note="桌上不放塔；换红/蓝衣物、纸箱等干扰物当背景",
             cross_cutting=True),
)

SCENARIO_BY_SID = {s.sid: s for s in SCENARIOS}
SCENARIO_BY_KEY = {s.key: s for s in SCENARIOS}
TOTAL_BUDGET = sum(s.budget for s in SCENARIOS)

#: 手上有几个块。采集计划能不能拍某个场景，取决于这个，不取决于意愿。
#: 现在是现场实际库存（2 红 + 1 蓝 + 1 塔顶）；补了块就改这里再用 --emit。
DEFAULT_INVENTORY: Dict[str, int] = {"red": 2, "blue": 1, "top": 1}


def parse_inventory(text: str) -> Dict[str, int]:
    """'red=2,blue=1,top=1' -> {...}。缺省项按 0 算。"""
    out: Dict[str, int] = {}
    for part in str(text).replace(" ", "").split(","):
        if not part:
            continue
        if "=" not in part:
            raise SystemExit(f"--inventory 要 key=n 形式，收到 {part!r}")
        k, v = part.split("=", 1)
        if k not in ("red", "blue", "top"):
            raise SystemExit(f"--inventory 的 key 只能是 red/blue/top，收到 {k!r}")
        out[k] = int(v)
    return out


def class_needs(name: str) -> Dict[str, int]:
    """塔结构类名 -> 需要几个什么颜色的块。

    类名是规范定义的（`RR`、`RB_TOP_R`、`BB_TOP_MIXED_RED_POS_X` 等）：
    取 `_TOP` 前面那段当层序，一个字符一层；带 `_TOP` 的再加一个塔顶。
    """
    base = name.split("_TOP", 1)[0]
    out: Dict[str, int] = {"red": 0, "blue": 0}
    for ch in base:
        if ch == "R":
            out["red"] += 1
        elif ch == "B":
            out["blue"] += 1
    if "_TOP" in name:
        out["top"] = 1
    return {k: v for k, v in out.items() if v}


def achievable_classes(inventory: Dict[str, int]) -> Tuple[str, ...]:
    """按库存推断哪些塔结构**物理上摆得出来**。

    必须独立于场景判断一次：S12/S13 是跨结构批次，maps_to 里列了
    RR/RB/BR/BB 四种，但库里只有 1 个蓝块时 BB 根本摆不出来 ——
    不按库存过滤，就会得出"BB 已被 S13 覆盖"这种假覆盖。
    """
    return tuple(name for name in TOWER_CLASSES
                 if all(n <= inventory.get(k, 0) for k, n in class_needs(name).items()))


def class_coverage(inventory: Dict[str, int]) -> Dict[str, Optional[str]]:
    """30 个塔结构类 -> 由哪个（可拍的）场景覆盖；覆盖不了给 None。

    这是回答"我只有这么多块，能覆盖到哪些结构"的唯一入口。
    """
    feasible = set(achievable_classes(inventory))
    owner: Dict[str, Optional[str]] = {name: None for name in TOWER_CLASSES}
    for sc in SCENARIOS:
        if not sc.available(inventory):
            continue
        for name in sc.maps_to:
            if name in feasible and owner.get(name) is None:
                owner[name] = sc.sid
    return owner


def resolve_scenario(text: str) -> Scenario:
    """接受 'S04' / 's04' / 'RR' / 'rr'。拼错给建议。"""
    t = text.strip()
    up = t.upper()
    if up in SCENARIO_BY_SID:
        return SCENARIO_BY_SID[up]
    if up in SCENARIO_BY_KEY:
        return SCENARIO_BY_KEY[up]
    import difflib

    pool = list(SCENARIO_BY_SID) + list(SCENARIO_BY_KEY)
    near = difflib.get_close_matches(up, pool, n=3, cutoff=0.4)
    hint = f"；你是不是要写 {near}？" if near else ""
    raise KeyError(f"未知采集场景 {text!r}{hint}（共 {len(SCENARIOS)} 个）")


# --------------------------------------------------------------------------- #
# 进度统计：扫 raw/sessions 里的 manifest
# --------------------------------------------------------------------------- #
@dataclass
class ScenarioProgress:
    sid: str
    have: int = 0
    by_view: Dict[Tuple[str, str], int] = None      # type: ignore[assignment]
    sessions: int = 0

    def __post_init__(self) -> None:
        if self.by_view is None:
            self.by_view = {}


@dataclass
class Progress:
    by_sid: Dict[str, ScenarioProgress]
    untagged: int = 0           # 既没场景也没 profile/别名的 session 张数
    untagged_sessions: List[str] = None      # type: ignore[assignment]
    missing_view: int = 0       # 有场景但没记机位的张数
    from_profile: int = 0       # 由 tower_profile 反推场景的张数（老批次）
    from_alias: int = 0         # 由 session_aliases.json 指定的张数
    roam: int = 0               # 一次连拍走位（角度未逐格记录）

    def __post_init__(self) -> None:
        if self.untagged_sessions is None:
            self.untagged_sessions = []

    def total_for(self, sid: str) -> int:
        p = self.by_sid.get(sid)
        return p.have if p else 0


ALIASES_PATH = Path(__file__).resolve().parents[1] / "capture" / "session_aliases.json"


def load_aliases(path: Path = ALIASES_PATH) -> Dict[str, str]:
    """手写 session -> 场景 的映射（给场景机制之前拍的老数据补标签用）。"""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}
    except Exception:  # noqa: BLE001
        return {}
    out: Dict[str, str] = {}
    for k, v in (data.get("aliases") or data).items():
        if isinstance(v, str):
            out[str(k)] = v.upper()
    return out


def _profile_to_scenario() -> Dict[str, str]:
    """塔结构 profile 名 -> 采集场景（S01..S11）。

    场景 S12/S13（整齐/错位）与结构正交，任何 profile 都推不到它们；
    S14/S15 由负样本 profile 反推。
    """
    out: Dict[str, str] = {}
    for sc in SCENARIOS:
        if sc.cross_cutting:
            continue
        for cls_name in sc.maps_to:
            out[cls_name] = sc.sid
    out["_EMPTY"] = "S15"
    out["_OCCLUDED"] = "S14"
    return out


def _count_images(session_dir: Path) -> int:
    """以磁盘上的图片数为准。

    为什么不信 manifest.counts.captured：同一目录跑第二轮时，manifest 会被
    第二轮的统计**覆盖**（只记本轮），而 frames.jsonl 是追加的。实测过一个
    session 目录里 240 张、manifest 却写 120 —— 按 manifest 算会少报一半。
    """
    n = 0
    rgb = session_dir / "rgb"
    if rgb.is_dir():
        for pat in ("*.png", "*.jpg", "*.jpeg"):
            n += sum(1 for _ in rgb.glob(pat))
    if n:
        return n
    # 退化：没有图片就数 frames.jsonl 的行
    fj = session_dir / "frames.jsonl"
    if fj.is_file():
        try:
            return sum(1 for line in fj.read_text(encoding="utf-8").splitlines() if line.strip())
        except Exception:  # noqa: BLE001
            return 0
    return 0


def scan_progress(sessions_dir: Path, aliases: Optional[Dict[str, str]] = None) -> Progress:
    """统计每个场景已拍多少张、每个机位格子多少张。

    场景归属顺序（可信度从高到低）：
      1. manifest.capture_scenario.sid —— 采集时就记了，最可信
      2. session_aliases.json          —— 人工补标的老数据
      3. manifest.tower_profile.name   —— 用 --profile 拍的老批次，反推场景
    目录名**不参与**判断：手改目录名太常见，按名字算会数错、让人把同一批拍两遍。
    """
    prog = Progress(by_sid={s.sid: ScenarioProgress(s.sid) for s in SCENARIOS})
    if not sessions_dir.is_dir():
        return prog
    aliases = load_aliases() if aliases is None else aliases
    prof_map = _profile_to_scenario()

    for mf in sorted(sessions_dir.glob("*/manifest.json")):
        sdir = mf.parent
        try:
            data = json.loads(mf.read_text(encoding="utf-8"))
        except Exception:  # noqa: BLE001
            continue
        n = _count_images(sdir)
        if n <= 0:
            n = int((data.get("counts") or {}).get("captured") or 0)
        if n <= 0:
            continue

        cs = data.get("capture_scenario") or {}
        sid = str(cs.get("sid") or "").upper()
        source = "scenario" if sid in prog.by_sid else None
        if sid not in prog.by_sid:
            sid = ""
        if not sid:
            alias = aliases.get(sdir.name) or aliases.get(str(data.get("session") or ""))
            if alias and str(alias).upper() in prog.by_sid:
                sid = str(alias).upper()
                source = "alias"
                prog.from_alias += n
        if not sid:
            prof = (data.get("tower_profile") or {}).get("name")
            sid = prof_map.get(str(prof), "") if prof else ""
            if sid:
                source = "profile"
                prog.from_profile += n

        if not sid:
            prog.untagged += n
            prog.untagged_sessions.append(sdir.name)
            continue

        p = prog.by_sid[sid]
        p.have += n
        p.sessions += 1
        view = cs.get("view") or {}
        yaw, pitch = view.get("yaw"), view.get("pitch")
        if yaw and pitch:
            key = (str(yaw), str(pitch))
            p.by_view[key] = p.by_view.get(key, 0) + n
        elif view.get("mode") == "roam":
            prog.roam += n                       # 一次连拍走位：角度未知但不报错
        else:
            prog.missing_view += n
        del source
    return prog


# --------------------------------------------------------------------------- #
# 拍摄顺序：先拍试验批，再按"每张照片的信息量"排
# --------------------------------------------------------------------------- #
#: 顺序理由（不是随便排的）：
#:   S01 先拍 —— 单块最简单，用它做**质量闸门**：这一批验收不过，后面 2,150 张别拍
#:   S03 次之 —— top200 是唯一只有一批数据来源的类（四个半红半蓝侧面），
#:                而且最难拍好，趁精力足、错了还能重拍
#:   S04–S07 —— 两层颜色组合，产线最常见的形状
#:   S08–S11 —— 带塔顶的三层塔
#:   S02      —— 单蓝（单块的几何已被 S01 覆盖，颜色差异一张就够）
#:   S12–S15 —— 跨结构的对齐/错位/遮挡/负样本，最后补
PRIORITY = ("S01", "S03", "S04", "S05", "S06", "S07",
            "S08", "S09", "S10", "S11", "S02", "S12", "S13", "S14", "S15")

#: 格子顺序：**先按俯仰、再按偏航**。同一个俯仰连续拍完 5 个偏航，
#: 少升降一次三脚架 —— 每次改高度都会碰相机，位置就偏了。
_CELL_ORDER = tuple((y, p) for (p, _pl, _t) in PITCH_VIEWS for (y, _yl, _yd) in YAW_VIEWS)


def next_cell(prog: Progress) -> Optional[Tuple[Scenario, Tuple[str, str], int]]:
    """下一个该拍的格子：返回 (场景, 格子, 还差几张)；全拍完返回 None。"""
    for sid in PRIORITY:
        s = SCENARIO_BY_SID[sid]
        p = prog.by_sid[sid]
        per = s.per_view_target()
        for cell in _CELL_ORDER:
            have = p.by_view.get(cell, 0)
            if have < per:
                return s, cell, per - have
    return None


def print_next(prog: Progress, inventory: Optional[Dict[str, int]] = None) -> None:
    """按场景粒度说"下一个拍什么"（口径：一场景一次连拍 150 张有效帧）。"""
    inv = DEFAULT_INVENTORY if inventory is None else inventory
    for sid in PRIORITY:
        s = SCENARIO_BY_SID[sid]
        miss = s.missing(inv)
        if miss:
            continue                                   # 块不够，跳过
        have = prog.total_for(sid)
        if have >= s.budget:
            continue
        left = s.budget - have
        print(f"下一个场景：{s.sid} {s.title}   还差 {left} 张（已有 {have}/{s.budget}）")
        if s.note:
            print(f"  摆放：{s.note}")
        print(f"\n    ./capture.sh --scenario {s.sid}"
              + (f" --count {left}" if have else "")
              + (f"\n    （会从第 {have + 1} 张接着编号，不覆盖已有文件）" if have else ""))

    blocked = [(s, s.missing(inv)) for s in SCENARIOS if s.missing(inv)]
    if blocked:
        print("\n  拍不了的场景（块不够）：")
        for s, miss in blocked:
            need = "、".join(f"{k}×{v}" for k, v in sorted(miss.items()))
            print(f"    {s.sid} {s.title:16s} 缺 {need}")

    if not any(not s.missing(inv) and prog.total_for(s.sid) < s.budget for s in SCENARIOS):
        print("\n  能拍的场景全部到量。")


# --------------------------------------------------------------------------- #
# 输出
# --------------------------------------------------------------------------- #
def print_scenarios(inventory: Optional[Dict[str, int]] = None) -> None:
    inv = DEFAULT_INVENTORY if inventory is None else inventory
    ok_n = sum(1 for s in SCENARIOS if s.available(inv))
    shootable = sum(s.budget for s in SCENARIOS if s.available(inv))
    print(f"共 {len(SCENARIOS)} 个采集场景，总预算 {TOTAL_BUDGET} 张"
          f"（YOLO 训练类别仍只有 3 类）")
    print(f"你的库存：红 {inv.get('red', 0)} / 蓝 {inv.get('blue', 0)} / 顶 {inv.get('top', 0)}"
          f"  ->  能拍 {ok_n} 个场景、{shootable} 张\n")
    hdr = f"  {'':2s} {'ID':4s} {'场景':20s} {'预算':>5s} {'需要':16s} 说明"
    print(hdr)
    print("  " + "-" * (len(hdr) + 26))
    for s in SCENARIOS:
        miss = s.missing(inv)
        mark = "  " if not miss else "✗ "
        need = "、".join(f"{k}×{v}" for k, v in sorted(s.needs.items())) or "—"
        tail = f"缺 {'、'.join(f'{k}×{v}' for k, v in sorted(miss.items()))}" if miss else s.note[:44]
        print(f"  {mark}{s.sid:4s} {s.title:20s} {s.budget:5d} {need:16s} {tail}")
    print("\n  用法： ./capture.sh --scenario S04      # 一次连拍 150 张有效帧")
    if any(s.missing(inv) for s in SCENARIOS):
        print("  块不够？改库存： --inventory red=2,blue=2,top=1")


def print_coverage(inventory: Optional[Dict[str, int]] = None) -> None:
    """30 个塔结构类，哪些能拍、哪些因为缺块拍不了。"""
    inv = DEFAULT_INVENTORY if inventory is None else inventory
    owner = class_coverage(inv)
    covered = [k for k, v in owner.items() if v]
    missing = [k for k, v in owner.items() if not v]
    print(f"塔结构覆盖（库存：红 {inv.get('red', 0)} / 蓝 {inv.get('blue', 0)} / "
          f"顶 {inv.get('top', 0)}）\n")
    print(f"  可覆盖 {len(covered)}/{len(TOWER_CLASSES)} 类")
    if missing:
        print(f"\n  覆盖不到（{len(missing)} 类）：")
        for name in missing:
            print(f"    ✗ {name}")
        print("\n  这些都是缺块导致的（同色叠放需要两个同色方块）。"
              "\n  补块后改 DEFAULT_INVENTORY 或 --inventory，再 --emit 即可。")
    else:
        print("  30 类全覆盖。")


def print_protocol(s: Scenario) -> None:
    n_cells = len(view_cells())
    per = s.per_view_target()
    print(f"\n{s.sid} {s.title}：预算 {s.budget} 张 = {n_cells} 个机位 × {per} 张")
    print("（逐格打勾，别在一个角度上拍满）\n")
    if s.note:
        print(f"  要点：{s.note}\n")
    print(f"  {'偏航':10s} " + "".join(f"{pl:20s}" for (_p, pl, _t) in PITCH_VIEWS))
    for yk, yl, ydeg in YAW_VIEWS:
        row = f"  {yl:10s} "
        for pk, _pl, _t in PITCH_VIEWS:
            row += f"{str(per) + ' 张':20s}"
        print(row)
    print()
    print("  机位命令示例（每个格子跑一次）：")
    for yk, yl, _ydeg in YAW_VIEWS[:2]:
        for pk, pl, _t in PITCH_VIEWS[:2]:
            print(f"    ./capture.sh --scenario {s.sid} --view {yk}:{pk} --count {per}")
    print(f"    ...（共 {n_cells} 个格子）")
    highs = [c for c in view_cells() if c[1] == "high"]
    print(f"\n  注意：只有 {len(highs)} 个 high 格子能看见塔顶面"
          f"（{', '.join(y for y, _ in highs)}），塔顶朝向那批只能在这儿验收。")


def print_progress(prog: Progress, sessions_dir: Path,
                   inventory: Optional[Dict[str, int]] = None) -> None:
    inv = DEFAULT_INVENTORY if inventory is None else inventory
    print(f"采集进度（{sessions_dir}）\n")
    print(f"  {'ID':4s} {'场景':22s} {'已拍':>5s} {'目标':>5s} {'剩余':>5s}  {'进度':>6s}  状态")
    print("  " + "-" * 88)
    for s in SCENARIOS:
        have = prog.total_for(s.sid)
        left = max(0, s.budget - have)
        pct = 100.0 * have / s.budget if s.budget else 100.0
        filled = min(20, int(pct / 5))          # 超额完成也不让进度条撑破表格
        bar = "#" * filled + "." * (20 - filled)
        miss = s.missing(inv)
        if miss:
            state = "缺块：" + "、".join(f"{k}×{v}" for k, v in sorted(miss.items()))
        else:
            state = "完成" if have >= s.budget else ("未开始" if have == 0 else "进行中")
        print(f"  {s.sid:4s} {s.title:22s} {have:5d} {s.budget:5d} {left:5d}  {bar} {state}")
    done = sum(min(prog.total_for(s.sid), s.budget) for s in SCENARIOS)
    shootable = sum(s.budget for s in SCENARIOS if s.available(inv))
    ok_done = sum(min(prog.total_for(s.sid), s.budget)
                  for s in SCENARIOS if s.available(inv))
    print(f"\n  合计：{done} / {TOTAL_BUDGET} 张（{100.0 * done / TOTAL_BUDGET:.1f}%）")
    if shootable != TOTAL_BUDGET:
        print(f"  按当前库存能拍 {shootable} 张，其中已完成 {ok_done} 张"
              f"（{100.0 * ok_done / shootable:.1f}%）")

    # 机位均衡检查：这是最容易翻车的地方
    problems = []
    for s in SCENARIOS:
        p = prog.by_sid[s.sid]
        if p.have == 0:
            continue
        per = s.per_view_target()
        cells = view_cells()
        empty = [c for c in cells if p.by_view.get(c, 0) == 0]
        if len(empty) > len(cells) // 2 and p.have >= per * 2:
            problems.append(f"{s.sid} {s.title}：{p.have} 张但 {len(empty)}/{len(cells)} 个机位还没有数据")
    if prog.roam:
        problems.append(f"{prog.roam} 张是连拍走位（角度未逐格记录）——"
                        "够了，但抽查时确认各角度都拍到了")
    if prog.missing_view:
        problems.append(f"有 {prog.missing_view} 张没记机位，无法核对角度覆盖")
    if prog.from_profile:
        problems.append(f"{prog.from_profile} 张是按 tower_profile 反推场景的（--profile 老批次），"
                        "机位未知")
    if prog.from_alias:
        problems.append(f"{prog.from_alias} 张是按 session_aliases.json 指定的场景，机位未知")
    if prog.untagged:
        problems.append(f"有 {prog.untagged} 张来自 {len(prog.untagged_sessions)} 个未标场景的 session"
                        f"：{', '.join(prog.untagged_sessions[:3])}（这些没算进进度）")
    if problems:
        print("\n  ⚠ 需要注意：")
        for p in problems:
            print(f"    - {p}")
    else:
        print("\n  机位覆盖看起来是均衡的。")

    print()
    print_next(prog)


def emit_scenarios_yaml(path: Path, inventory: Optional[Dict[str, int]] = None) -> None:
    import yaml

    payload = {
        "note": "本文件由 r8/taxonomy/capture_plan.py --emit 生成，不要手改。"
                "15 个采集场景 ≠ 30 个塔结构 ≠ 3 个训练类别，详见 r8/docs/collection_plan.md",
        "total_budget": TOTAL_BUDGET,
        "view_grid": {
            "yaw": [{"key": k, "label": cn, "deg": d} for k, cn, d in YAW_VIEWS],
            "pitch": [{"key": k, "label": cn, "sees_top_face": t} for k, cn, t in PITCH_VIEWS],
            "n_cells": len(view_cells()),
        },
        "inventory": dict(DEFAULT_INVENTORY),
        "shootable_budget": sum(s.budget for s in SCENARIOS
                                if s.available(DEFAULT_INVENTORY)),
        "uncovered_classes": [k for k, v in class_coverage(DEFAULT_INVENTORY).items() if not v],
        "scenarios": [{**s.as_dict(),
                       "available": s.available(DEFAULT_INVENTORY)}
                      for s in SCENARIOS],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(payload, allow_unicode=True, sort_keys=False),
                    encoding="utf-8")


def main(argv: Optional[List[str]] = None) -> int:
    here = Path(__file__).resolve()
    root = here.parents[1] if len(here.parents) > 1 else here.parent
    ap = argparse.ArgumentParser(description="R8 采集计划：15 场景 × 15 机位")
    ap.add_argument("--list", action="store_true", help="列出 15 个场景与预算")
    ap.add_argument("--protocol", metavar="SID", help="打印某个场景的 15 格拍摄清单")
    ap.add_argument("--progress", action="store_true", help="统计已拍进度")
    ap.add_argument("--sessions", default=str(root / "raw" / "sessions"),
                    help="session 根目录（默认 r8/raw/sessions）")
    ap.add_argument("--next", action="store_true", help="告诉我下一个该拍哪个场景")
    ap.add_argument("--coverage", action="store_true",
                    help="30 个塔结构里，按当前库存能覆盖哪些")
    ap.add_argument("--inventory", metavar="red=2,blue=1,top=1",
                    help="手上有几个块（默认用 DEFAULT_INVENTORY）")
    ap.add_argument("--emit", action="store_true", help="生成 r8/capture/scenarios.yaml")
    ap.add_argument("--alias", metavar="SESSION=SID", action="append", default=[],
                    help="给已有 session 指定场景并写入 session_aliases.json，"
                         "如 --alias RR_aligned_001=S12")
    ap.add_argument("--aliases-path", default=str(ALIASES_PATH))
    a = ap.parse_args(argv)
    inv = parse_inventory(a.inventory) if a.inventory else dict(DEFAULT_INVENTORY)

    if a.emit:
        p = root / "capture" / "scenarios.yaml"
        emit_scenarios_yaml(p)
        print(f"已生成 {p}")
    if a.list:
        print_scenarios(inv)
    if a.coverage:
        print_coverage(inv)
    if a.protocol:
        print_protocol(resolve_scenario(a.protocol))
    if a.alias:
        p = Path(a.aliases_path).expanduser()
        data = {}
        if p.is_file():
            try:
                data = json.loads(p.read_text(encoding="utf-8"))
            except Exception:  # noqa: BLE001
                data = {}
        aliases = data.get("aliases") or {}
        for item in a.alias:
            if "=" not in item:
                raise SystemExit(f"--alias 需要 SESSION=SID 形式，收到 {item!r}")
            sess, sid = item.split("=", 1)
            sid = sid.strip().upper()
            if sid not in SCENARIO_BY_SID:
                raise SystemExit(f"未知场景 {sid!r}；--list 看 15 个")
            aliases[sess.strip()] = sid
            print(f"已指定：{sess.strip()} -> {sid}")
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps({"aliases": aliases}, ensure_ascii=False, indent=2),
                     encoding="utf-8")
        print(f"已写入 {p}")
    if a.progress:
        print_progress(scan_progress(Path(a.sessions).expanduser()),
                       Path(a.sessions), inv)
    if a.next:
        print_next(scan_progress(Path(a.sessions).expanduser()), inv)
    if not (a.list or a.protocol or a.progress or a.emit or a.next or a.coverage):
        print_scenarios(inv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
