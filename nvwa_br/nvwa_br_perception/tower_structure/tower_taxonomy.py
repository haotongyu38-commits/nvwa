#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R8 塔分类体系：YOLO 训练 3 类 + 塔结构 30 类 + 对齐属性 + 状态码

**两层命名，不要混在一起。**

* **YOLO 训练类别（3 类）** —— 只给 CVAT 用，每个实例独立 bbox + 8 角点：
  `block350_red` / `block350_blue` / `top200`。
* **塔结构类别（30 类）** —— 由"实例 + 颜色自下而上 + 塔顶朝上面"组合推理得到，
  **不需要在 CVAT 建 30 个类别**，也不需要训练 30 类模型。

规矩写死在这里，别处不许再定义一遍：

| 层数 | 类数 | 名字 |
| --- | --- | --- |
| 单层（1 个 350） | 2 | `R` `B` |
| 双层（2 个 350） | 4 | `RR` `RB` `BR` `BB` |
| 三层（2 个 350 + top200） | 24 | `{RR,RB,BR,BB}_TOP_{R,B,MIXED_RED_±X/±Y}` |

对齐状态**不是类别**，是每两层之间的属性，而且**必须存数值**
（`dx_mm` / `dy_mm` / `yaw_deg` / `tilt_deg`），因为一座塔可能同时偏又歪；
只给一个标签会把可用的量测信息丢掉。

⚠️ **塔参考坐标系必须有外部锚点。** 纯色方块绕竖直轴 90° 对称，单看几何
`POS_X` 和 `POS_Y` 是分不开的（差 90° 旋转，图像上无法区分）。所以
`TOP_MIXED_RED_*` 只有在 `tower_frame_source` 明确时才能输出；否则一律降级成
`top_up_face="MIXED"` + `TOP_FACE_UNKNOWN`，不允许猜方向。

本模块不依赖 ROS / OpenCV，纯标准库 + PyYAML（只在读写文件时用）。
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

# --------------------------------------------------------------------------- #
# 一、YOLO 训练类别（CVAT 里就建这 3 个）
# --------------------------------------------------------------------------- #
BLOCK350_RED = "block350_red"
BLOCK350_BLUE = "block350_blue"
TOP200 = "top200"

YOLO_CLASSES: Dict[int, str] = {0: BLOCK350_RED, 1: BLOCK350_BLUE, 2: TOP200}
YOLO_CLASS_IDS = {v: k for k, v in YOLO_CLASSES.items()}

#: 每个实例的角点数（见 docs/keypoint_pose_spec.md）
KPT_SHAPE = (8, 3)

#: 每类物体的边长（米），Pose 求解用
EDGE_M = {BLOCK350_RED: 0.350, BLOCK350_BLUE: 0.350, TOP200: 0.200}

# --------------------------------------------------------------------------- #
# 二、塔结构类别
# --------------------------------------------------------------------------- #
R, B = "R", "B"                      # 350 方块的颜色

TOP_PURE_RED = "R"                   # 纯红面朝上
TOP_PURE_BLUE = "B"                  # 纯蓝面朝上
TOP_MIXED = "M"                      # 混色面朝上

#: 混色面的红半面朝向，**相对塔参考坐标系**（不是相对相机！）
MIXED_AXES = ("+X", "-X", "+Y", "-Y")

#: 轴 -> 类名后缀
_AXIS_TO_TOKEN = {"+X": "POS_X", "-X": "NEG_X", "+Y": "POS_Y", "-Y": "NEG_Y"}
_TOKEN_TO_AXIS = {v: k for k, v in _AXIS_TO_TOKEN.items()}

_BASE_PAIR_NAMES = ("RR", "RB", "BR", "BB")


@dataclass(frozen=True)
class TowerClass:
    """一个塔结构类别。

    `layers` 是 350 方块的颜色，**自下而上**；`top_face` 为 None 表示没有 top200。
    """

    name: str
    layers: Tuple[str, ...]
    top_face: Optional[str] = None            # None | 'R' | 'B' | 'M'
    mixed_red_axis: Optional[str] = None      # None | '+X' | '-X' | '+Y' | '-Y'

    @property
    def n_layers(self) -> int:
        """总层数（含 top200）。"""
        return len(self.layers) + (1 if self.top_face else 0)

    @property
    def has_top(self) -> bool:
        return self.top_face is not None

    @property
    def color_order(self) -> str:
        """颜色顺序字符串（350 各层，自下而上），如 'RB'。"""
        return "".join(self.layers)

    def describe(self) -> str:
        cn = {R: "红", B: "蓝"}
        parts = [f"{i + 1}层{cn[c]}" for i, c in enumerate(self.layers)]
        if self.top_face == TOP_PURE_RED:
            parts.append("塔顶：纯红面朝上")
        elif self.top_face == TOP_PURE_BLUE:
            parts.append("塔顶：纯蓝面朝上")
        elif self.top_face == TOP_MIXED:
            parts.append(f"塔顶：混色面朝上，红半面朝 {self.mixed_red_axis}")
        return "；".join(parts)

    def as_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "layers": list(self.layers),
            "top_face": self.top_face,
            "mixed_red_axis": self.mixed_red_axis,
            "n_layers": self.n_layers,
            "color_order": self.color_order,
            "describe": self.describe(),
        }


def _top_suffix(top_face: str, mixed_red_axis: Optional[str]) -> str:
    if top_face == TOP_PURE_RED:
        return "TOP_R"
    if top_face == TOP_PURE_BLUE:
        return "TOP_B"
    if top_face == TOP_MIXED:
        if mixed_red_axis not in _AXIS_TO_TOKEN:
            raise ValueError(f"混色朝上必须给 mixed_red_axis ∈ {MIXED_AXES}，收到 {mixed_red_axis!r}")
        return f"TOP_MIXED_RED_{_AXIS_TO_TOKEN[mixed_red_axis]}"
    raise ValueError(f"未知 top_face={top_face!r}（应为 'R' / 'B' / 'M'）")


def _build_all() -> Dict[str, TowerClass]:
    out: Dict[str, TowerClass] = {}
    # 单层
    for c in (R, B):
        tc = TowerClass(name=c, layers=(c,))
        out[tc.name] = tc
    # 双层
    for b0 in (R, B):
        for b1 in (R, B):
            tc = TowerClass(name=b0 + b1, layers=(b0, b1))
            out[tc.name] = tc
    # 三层：4 种底色组合 × 6 种塔顶状态 = 24
    for pair in _BASE_PAIR_NAMES:
        layers = (pair[0], pair[1])
        for top_face, axis in ([(TOP_PURE_RED, None), (TOP_PURE_BLUE, None)]
                               + [(TOP_MIXED, ax) for ax in MIXED_AXES]):
            name = f"{pair}_{_top_suffix(top_face, axis)}"
            tc = TowerClass(name=name, layers=layers, top_face=top_face,
                            mixed_red_axis=axis)
            out[tc.name] = tc
    return out


#: 全部 30 个塔结构类别
TOWER_CLASSES: Dict[str, TowerClass] = _build_all()

#: 按层数分组，便于按采集批次挑类
TOWER_CLASSES_BY_DEPTH: Dict[int, List[str]] = {
    1: [n for n, c in TOWER_CLASSES.items() if c.n_layers == 1],
    2: [n for n, c in TOWER_CLASSES.items() if c.n_layers == 2],
    3: [n for n, c in TOWER_CLASSES.items() if c.n_layers == 3],
}


def parse_tower_class(name: str) -> TowerClass:
    """类名 -> 结构。拼错时给出最接近的类名，不要只抛 KeyError。"""
    key = name.strip()
    if key in TOWER_CLASSES:
        return TOWER_CLASSES[key]
    import difflib

    near = difflib.get_close_matches(key, list(TOWER_CLASSES), n=3, cutoff=0.5)
    hint = f"；你是不是要写 {near}？" if near else ""
    raise KeyError(f"未知塔结构类别 {name!r}{hint}（共 {len(TOWER_CLASSES)} 个合法类名）")


def compose_tower_class(layers: Sequence[str], top_face: Optional[str] = None,
                        mixed_red_axis: Optional[str] = None) -> TowerClass:
    """由"颜色自下而上 + 塔顶朝上面"组合出结构类别。

    约束（违反即报错，不静默纠正）：
      * 350 方块层数 ∈ {1, 2}
      * 有 top200 时层数必须是 3（即 layers 恰好 2 层）
      * 混色朝上必须给 mixed_red_axis
    """
    layers = tuple(layers)
    if not layers:
        raise ValueError("layers 不能为空")
    if len(layers) > 2:
        raise ValueError(f"350 方块最多 2 层（第 3 层是 top200），收到 {len(layers)} 层")
    for c in layers:
        if c not in (R, B):
            raise ValueError(f"层颜色只能是 'R' / 'B'，收到 {c!r}")
    if top_face is None:
        if mixed_red_axis is not None:
            raise ValueError("没有塔顶时不该给 mixed_red_axis")
        name = "".join(layers)
    else:
        if len(layers) != 2:
            raise ValueError("有 top200 时必须是 3 层塔（2 个 350 + top200）")
        if top_face != TOP_MIXED and mixed_red_axis is not None:
            raise ValueError("纯色朝上时不该给 mixed_red_axis")
        name = f"{layers[0]}{layers[1]}_{_top_suffix(top_face, mixed_red_axis)}"
    return TowerClass(name=name, layers=layers, top_face=top_face,
                      mixed_red_axis=mixed_red_axis)


# --------------------------------------------------------------------------- #
# 三、对齐状态：不是类别，是带数值的属性
# --------------------------------------------------------------------------- #
ALIGNED = "ALIGNED"
MISALIGNED = "MISALIGNED"
ALIGN_UNKNOWN = "UNKNOWN"

#: 单项超限时打的具体标记（一座塔可能同时命中多个）
FLAG_SHIFT_X_POS = "SHIFT_X_POS"
FLAG_SHIFT_X_NEG = "SHIFT_X_NEG"
FLAG_SHIFT_Y_POS = "SHIFT_Y_POS"
FLAG_SHIFT_Y_NEG = "SHIFT_Y_NEG"
FLAG_YAW_POS = "YAW_POS"
FLAG_YAW_NEG = "YAW_NEG"
FLAG_TILTED = "TILTED"

ALIGN_FLAGS = (FLAG_SHIFT_X_POS, FLAG_SHIFT_X_NEG, FLAG_SHIFT_Y_POS, FLAG_SHIFT_Y_NEG,
               FLAG_YAW_POS, FLAG_YAW_NEG, FLAG_TILTED)


@dataclass
class AlignmentConfig:
    """对齐判定门限。**这些值是工程取舍，不是物理常数**，随产线公差改。"""

    shift_tol_mm: float = 8.0      # 水平错位容差
    yaw_tol_deg: float = 2.0       # 绕竖直轴旋转容差
    tilt_tol_deg: float = 2.0      # 倾斜容差


def classify_pair(dx_mm: float, dy_mm: float, yaw_deg: float, tilt_deg: float,
                  cfg: Optional[AlignmentConfig] = None) -> Dict[str, Any]:
    """两层之间的相对位姿 -> 粗标签 + 具体标记 + **原始数值**。

    只给一个 `SHIFT_X_POS` 是不够的：塔同时偏又歪时这个标签会丢掉一半信息，
    下游要纠正量就必须拿到数值，所以这里永远把 dx/dy/yaw/tilt 一起回传。
    """
    cfg = cfg or AlignmentConfig()
    vals = (dx_mm, dy_mm, yaw_deg, tilt_deg)
    if any(v is None or (isinstance(v, float) and v != v) for v in vals):
        return {"class": ALIGN_UNKNOWN, "flags": [], "dx_mm": dx_mm, "dy_mm": dy_mm,
                "yaw_deg": yaw_deg, "tilt_deg": tilt_deg}

    flags: List[str] = []
    if dx_mm > cfg.shift_tol_mm:
        flags.append(FLAG_SHIFT_X_POS)
    elif dx_mm < -cfg.shift_tol_mm:
        flags.append(FLAG_SHIFT_X_NEG)
    if dy_mm > cfg.shift_tol_mm:
        flags.append(FLAG_SHIFT_Y_POS)
    elif dy_mm < -cfg.shift_tol_mm:
        flags.append(FLAG_SHIFT_Y_NEG)
    if yaw_deg > cfg.yaw_tol_deg:
        flags.append(FLAG_YAW_POS)
    elif yaw_deg < -cfg.yaw_tol_deg:
        flags.append(FLAG_YAW_NEG)
    if abs(tilt_deg) > cfg.tilt_tol_deg:
        flags.append(FLAG_TILTED)

    return {"class": MISALIGNED if flags else ALIGNED, "flags": flags,
            "dx_mm": round(float(dx_mm), 1), "dy_mm": round(float(dy_mm), 1),
            "yaw_deg": round(float(yaw_deg), 2), "tilt_deg": round(float(tilt_deg), 2)}


# --------------------------------------------------------------------------- #
# 四、其他状态码
# --------------------------------------------------------------------------- #
STATE_OK = "OK"
STATE_EMPTY = "EMPTY"
STATE_PARTIALLY_VISIBLE = "PARTIALLY_VISIBLE"
STATE_OCCLUDED = "OCCLUDED"
STATE_INVALID_STRUCTURE = "INVALID_STRUCTURE"
STATE_UNKNOWN = "UNKNOWN"

TOWER_STATES = (STATE_OK, STATE_EMPTY, STATE_PARTIALLY_VISIBLE, STATE_OCCLUDED,
                STATE_INVALID_STRUCTURE, STATE_UNKNOWN)

FLAG_TOP_FACE_UNKNOWN = "TOP_FACE_UNKNOWN"
FLAG_TOP_ABSENT = "TOP_ABSENT"

#: 塔顶朝上面
UP_FACE_RED = "RED"
UP_FACE_BLUE = "BLUE"
UP_FACE_MIXED = "MIXED"
UP_FACE_UNKNOWN = "UNKNOWN"

#: 塔参考坐标系来源。UNKNOWN 时禁止输出 `TOP_MIXED_RED_*`。
#: 塔参考系从哪来。R8 定案：**不使用 AprilTag / 任何视觉标记**。
#: 三方块是 90° 正方形对称的，纯色方块自身给不出坐标轴，必须靠外部参考。
FRAME_SOURCES = (
    "TABLE_EDGE",    # 采集阶段：桌面/建塔区的固定边缘当 +X/+Y（人手可复现）
    "MAP",           # 比赛阶段：雷达定位给出的 map 坐标系 + 相机外参
    "JIG",           # 可选：建塔夹具/限位块本身定义了方向
    "UNKNOWN",       # 参考系不可靠 —— 此时一律不输出方向，不猜
)

#: 哪些参考系是"可复现"的（能在多帧/多次会话间保持一致）
REPRODUCIBLE_FRAME_SOURCES = ("TABLE_EDGE", "MAP", "JIG")

#: 旧名字兼容：MARKER 已废弃（R8 不用标记），读进来当成 UNKNOWN 而不是报错
_FRAME_ALIASES = {"MARKER": "UNKNOWN", "ROBOT_START": "UNKNOWN"}


# --------------------------------------------------------------------------- #
# 五、组合成最终观测
# --------------------------------------------------------------------------- #
def derive_layers(instances: Sequence[Dict[str, Any]]) -> Tuple[Tuple[str, ...], bool]:
    """实例列表 -> （350 颜色自下而上, 是否有 top200）。

    实例只需带 `class` 和可选的 `t_z_m`（或 `bottom_z_m`）：有高度就按高度排，
    没有就按给定顺序（调用方从结构推理拿到顺序时用）。层数不合法时抛错，
    由调用方转成 INVALID_STRUCTURE。
    """
    blocks = [i for i in instances if i.get("class") in (BLOCK350_RED, BLOCK350_BLUE)]
    tops = [i for i in instances if i.get("class") == TOP200]
    if len(tops) > 1:
        raise ValueError(f"top200 只应有一个，收到 {len(tops)} 个")
    if len(blocks) > 2:
        raise ValueError(f"350 方块最多 2 层，收到 {len(blocks)} 个")

    keyed = [(float(b.get("bottom_z_m", b.get("t_z_m", 0.0))), b) for b in blocks]
    keyed.sort(key=lambda p: p[0])
    layers = tuple(R if b["class"] == BLOCK350_RED else B for _, b in keyed)
    return layers, bool(tops)


def build_observation(layers: Sequence[str],
                      top_face: Optional[str] = None,
                      mixed_red_axis: Optional[str] = None,
                      tower_frame_source: str = "UNKNOWN",
                      pairs: Optional[Dict[str, Tuple[float, float, float, float]]] = None,
                      state: str = STATE_OK,
                      align_cfg: Optional[AlignmentConfig] = None,
                      flags: Optional[Iterable[str]] = None) -> Dict[str, Any]:
    """产出最终 `TowerObservation` 的塔级字段（section 五 那种结构）。

    参数
    ----
    layers            : 350 颜色自下而上，如 ('R','B')
    top_face          : 'R' 纯红朝上 / 'B' 纯蓝朝上 / 'M' 混色朝上 / None 无塔顶
    mixed_red_axis    : 混色面红半面朝向，**相对塔参考系**
    tower_frame_source: 塔参考系从哪来；'UNKNOWN' 时混色方向一律降级为未知
    pairs             : {"base_middle": (dx,dy,yaw,tilt), "middle_top": (...)}
    """
    flags = list(flags or [])
    top_face = top_face if top_face in (None, TOP_PURE_RED, TOP_PURE_BLUE, TOP_MIXED) else None

    # --- 混色方向：没有外部锚点就只能说"混色面朝上"，不许猜 ±X/±Y ---
    tower_frame_source = _FRAME_ALIASES.get(
        str(tower_frame_source or "UNKNOWN").upper(), str(tower_frame_source or "UNKNOWN").upper())

    if top_face == TOP_MIXED:
        if tower_frame_source not in REPRODUCIBLE_FRAME_SOURCES \
                or mixed_red_axis not in MIXED_AXES:
            FLAG = FLAG_TOP_FACE_UNKNOWN
            if FLAG not in flags:
                flags.append(FLAG)
            mixed_red_axis = None
            if state == STATE_OK:
                state = STATE_PARTIALLY_VISIBLE   # 结构方向不确定，不能算完全观测

    tower_class: Optional[str] = None
    err: Optional[str] = None
    try:
        if state in (STATE_EMPTY, STATE_UNKNOWN, STATE_INVALID_STRUCTURE):
            tower_class = None
        elif top_face == TOP_MIXED and mixed_red_axis is None:
            # 混色朝上但方向不可知：**结构本身是合法的**（2 个 350 + top200），
            # 只是够不到 30 类里那个具体名字。这不是 INVALID_STRUCTURE——
            # 判成非法结构会让下游以为"塔有问题"，而其实只是我们看不见方向。
            tower_class = None
        else:
            tc = compose_tower_class(layers, top_face, mixed_red_axis)
            tower_class = tc.name
    except ValueError as exc:
        tower_class = None
        state = STATE_INVALID_STRUCTURE
        err = str(exc)

    up_face = {TOP_PURE_RED: UP_FACE_RED, TOP_PURE_BLUE: UP_FACE_BLUE,
               TOP_MIXED: UP_FACE_MIXED, None: UP_FACE_UNKNOWN}[top_face]

    obs: Dict[str, Any] = {
        "tower_class": tower_class,
        "tower_state": state,
        "color_order": "".join(layers),
        "top_present": top_face is not None,
        "top_up_face": up_face,
        "mixed_red_axis": mixed_red_axis,
        "tower_frame_source": tower_frame_source,
        # 方向类字段（混色面 ±X/±Y）是否可信。下游拿它决定要不要走方向分支，
        # 而不是靠 mixed_red_axis 是否为 None 去猜。
        "direction_reliable": tower_frame_source in REPRODUCIBLE_FRAME_SOURCES
        and mixed_red_axis is not None,
        "alignment": ALIGN_UNKNOWN,
        "alignment_flags": [],
        "pairs": {},
        "flags": flags,
    }
    if not top_face:
        if FLAG_TOP_ABSENT not in obs["flags"]:
            obs["flags"].append(FLAG_TOP_ABSENT)

    # --- 对齐：每个相邻层对都要独立记录 ---
    if pairs:
        worst = ALIGNED
        all_flags: List[str] = []
        for pair_name, (dx, dy, yaw, tilt) in pairs.items():
            got = classify_pair(dx, dy, yaw, tilt, align_cfg)
            obs["pairs"][pair_name] = got
            if got["class"] == ALIGN_UNKNOWN:
                worst = ALIGN_UNKNOWN
            elif got["class"] == MISALIGNED and worst == ALIGNED:
                worst = MISALIGNED
            for f in got["flags"]:
                if f not in all_flags:
                    all_flags.append(f)
            # 兼容 section 五 的扁平写法：base_middle_dx_mm 这种
            obs[f"{pair_name}_dx_mm"] = got["dx_mm"]
            obs[f"{pair_name}_dy_mm"] = got["dy_mm"]
            obs[f"{pair_name}_yaw_deg"] = got["yaw_deg"]
            obs[f"{pair_name}_tilt_deg"] = got["tilt_deg"]
        obs["alignment"] = worst
        obs["alignment_flags"] = all_flags

    if err:
        obs["error"] = err
    return obs


# --------------------------------------------------------------------------- #
# 六、生成配套文件（单一真源：本模块 -> yaml / profiles / CVAT 标签）
# --------------------------------------------------------------------------- #
def emit_tower_classes_yaml(path: Path) -> None:
    import yaml

    payload = {
        "note": "本文件由 r8/taxonomy/tower_taxonomy.py 生成，不要手改；改逻辑去改代码。",
        "n_classes": len(TOWER_CLASSES),
        "yolo_classes": YOLO_CLASSES,
        "kpt_shape": list(KPT_SHAPE),
        "classes": [TOWER_CLASSES[n].as_dict() for n in TOWER_CLASSES],
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(payload, allow_unicode=True, sort_keys=False),
                    encoding="utf-8")


def _profile_for(tc: TowerClass) -> Dict[str, Any]:
    """一个塔结构 -> 一条采集 profile。"""
    # 前缀：短、可读、能直接从文件名看出结构
    prefix = tc.name.lower().replace("_top_", "_").replace("mixed_red_", "") + "_"
    return {
        "session": f"{tc.name}_001",
        "prefix": prefix,
        "label": tc.name,
        "expected": tc.as_dict(),
        "notes": tc.describe(),
    }


def emit_profiles_yaml(path: Path) -> None:
    import yaml

    profiles: Dict[str, Any] = {}
    for name in TOWER_CLASSES:
        profiles[name] = _profile_for(TOWER_CLASSES[name])
    # 额外：负样本批次（空场景 / 遮挡），不参与 30 类
    profiles["_EMPTY"] = {
        "session": "EMPTY_001", "prefix": "empty_", "label": "EMPTY",
        "expected": None, "notes": "空场景负样本：桌面上没有塔",
    }
    profiles["_OCCLUDED"] = {
        "session": "OCCLUDED_001", "prefix": "occ_", "label": "OCCLUDED",
        "expected": None, "notes": "部分遮挡负样本：塔被手/纸板挡住一部分",
    }
    payload = {
        "note": "本文件由 r8/taxonomy/tower_taxonomy.py --emit-profiles 生成，不要手改。"
                "采集时用 ./capture.sh --profile <结构名> 直接切换。",
        "defaults": {"interval": 0.2, "count": 120},
        "profiles": profiles,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump(payload, allow_unicode=True, sort_keys=False),
                    encoding="utf-8")


KPT_NAMES = [
    "0_bottom_front_left", "1_bottom_front_right", "2_bottom_back_right",
    "3_bottom_back_left", "4_top_front_left", "5_top_front_right",
    "6_top_back_right", "7_top_back_left",
]
_CLASS_COLORS = {BLOCK350_RED: "#e05252", BLOCK350_BLUE: "#4a6ee0", TOP200: "#e0c04a"}


def emit_cvat_labels_json(path: Path) -> None:
    """生成 3 个 skeleton 标签（各 8 个角点），供 CVAT 建任务时导入。

    ⚠️ 这个文件按 CVAT 2.x 的 label spec 结构生成（`type: skeleton` + `sublabels`），
    但**没有在真实 CVAT 实例上验证过**。导不进去就在 CVAT 里手动建 3 个
    "keypoints/skeleton" 标签、按 KPT_NAMES 顺序加 8 个点即可。
    """
    labels = []
    for cid in sorted(YOLO_CLASSES):
        name = YOLO_CLASSES[cid]
        labels.append({
            "name": name,
            "attributes": [],
            "type": "skeleton",
            "color": _CLASS_COLORS[name],
            "sublabels": [
                {"name": kpt, "attributes": [], "type": "points", "color": "#ffffff"}
                for kpt in KPT_NAMES
            ],
        })
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(labels, ensure_ascii=False, indent=2), encoding="utf-8")


# --------------------------------------------------------------------------- #
def _print_table(rows: Iterable[Sequence[Any]], widths: Sequence[int]) -> None:
    for r in rows:
        print("  ".join(str(c).ljust(w) for c, w in zip(r, widths)))


def main(argv: Optional[List[str]] = None) -> int:
    here = Path(__file__).resolve()
    root = here.parents[1] if len(here.parents) > 1 else here.parent
    ap = argparse.ArgumentParser(description="R8 塔分类体系：校验 / 生成配套文件 / 查询")
    ap.add_argument("--emit-yaml", action="store_true",
                    help="生成 r8/taxonomy/tower_classes.yaml")
    ap.add_argument("--emit-profiles", action="store_true",
                    help="生成 r8/capture/profiles.yaml（采集用）")
    ap.add_argument("--emit-cvat", action="store_true",
                    help="生成 r8/annotations/cvat_pose_labels.json")
    ap.add_argument("--list", action="store_true", help="列出 30 个塔结构类别")
    ap.add_argument("--parse", metavar="NAME", help="解析一个塔结构类名")
    a = ap.parse_args(argv)

    if a.emit_yaml:
        p = root / "taxonomy" / "tower_classes.yaml"
        emit_tower_classes_yaml(p)
        print(f"已生成 {p}")
    if a.emit_profiles:
        p = root / "capture" / "profiles.yaml"
        emit_profiles_yaml(p)
        print(f"已生成 {p}")
    if a.emit_cvat:
        p = root / "annotations" / "cvat_pose_labels.json"
        emit_cvat_labels_json(p)
        print(f"已生成 {p}")
    if a.list:
        print(f"共 {len(TOWER_CLASSES)} 个塔结构类别（YOLO 训练只有 {len(YOLO_CLASSES)} 类）\n")
        _print_table([("层数", "类名", "自下而上", "塔顶", "说明")],
                     (6, 26, 10, 8, 40))
        _print_table([("---", "---", "---", "---", "---")], (6, 26, 10, 8, 40))
        for name, tc in TOWER_CLASSES.items():
            _print_table([(tc.n_layers, name, tc.color_order,
                           (tc.top_face or "-"), tc.describe())],
                         (6, 26, 10, 8, 40))
    if a.parse:
        tc = parse_tower_class(a.parse)
        print(json.dumps(tc.as_dict(), ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
