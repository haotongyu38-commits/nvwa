"""路径分析的纯数学部分，不 import ROS，便于离线单测。

回答的问题很具体：**这条路让我怎么走**——每一段平移多少、转向多少。
四舵轮全向底盘可以原地转、可以横移，所以 dx/dy/dyaw 分解比"距离+航向"更有用。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from nvwa_lio_accuracy.track_math import wrap_pi


@dataclass(frozen=True)
class Segment:
    index: int
    cumulative_m: float
    step_m: float
    heading_deg: float
    dx_m: float
    dy_m: float
    dyaw_deg: float


@dataclass(frozen=True)
class PathSummary:
    segments: tuple[Segment, ...]
    total_length_m: float
    net_dx_m: float
    net_dy_m: float
    net_distance_m: float
    total_turn_deg: float          # 各段 |dyaw| 之和（真实转向工作量）
    net_turn_deg: float            # 首尾航向差（净朝向变化）
    bounding_box_m: tuple[float, float]


def analyze_path(points: list[tuple[float, float, float]]) -> PathSummary:
    """把 (x, y, yaw) 序列变成逐段位移表。

    非法点（NaN/inf）直接跳过，不污染统计。
    """
    clean = [
        (x, y, yaw) for x, y, yaw in points
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)
    ]
    if len(clean) < 2:
        return PathSummary((), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, (0.0, 0.0))

    segments: list[Segment] = []
    cumulative = 0.0
    total_turn = 0.0
    for index, ((x0, y0, yaw0), (x1, y1, yaw1)) in enumerate(
            zip(clean, clean[1:]), start=1):
        dx, dy = x1 - x0, y1 - y0
        step = math.hypot(dx, dy)
        cumulative += step
        dyaw = wrap_pi(yaw1 - yaw0)
        total_turn += abs(dyaw)
        segments.append(Segment(
            index=index,
            cumulative_m=cumulative,
            step_m=step,
            heading_deg=math.degrees(math.atan2(dy, dx)),
            dx_m=dx,
            dy_m=dy,
            dyaw_deg=math.degrees(dyaw),
        ))

    xs = [p[0] for p in clean]
    ys = [p[1] for p in clean]
    net_dx = clean[-1][0] - clean[0][0]
    net_dy = clean[-1][1] - clean[0][1]
    return PathSummary(
        segments=tuple(segments),
        total_length_m=cumulative,
        net_dx_m=net_dx,
        net_dy_m=net_dy,
        net_distance_m=math.hypot(net_dx, net_dy),
        total_turn_deg=math.degrees(total_turn),
        net_turn_deg=math.degrees(wrap_pi(clean[-1][2] - clean[0][2])),
        bounding_box_m=(max(xs) - min(xs), max(ys) - min(ys)),
    )


def thin_indices(count: int, limit: int) -> list[int]:
    """把 count 个点均匀抽稀到不超过 limit 个，但始终保留首尾。"""
    if limit <= 0 or count <= limit:
        return list(range(count))
    if limit == 1:
        return [0]
    step = (count - 1) / (limit - 1)
    picked = sorted({int(round(i * step)) for i in range(limit)})
    if picked[0] != 0:
        picked.insert(0, 0)
    if picked[-1] != count - 1:
        picked.append(count - 1)
    return picked
