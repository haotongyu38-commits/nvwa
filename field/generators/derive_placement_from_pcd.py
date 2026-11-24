#!/usr/bin/env python3
"""从先验点云反推场地摆放（候选值，不是官方值）。

背景：官方规则给的是**标称几何**（层高、坡道、台阶），但场地在 `map` 里
落在哪儿、边界多大、八塔在哪，规则里没有。这部分只能实测或从点云推。

本工具做纯几何检测，**不依赖 PCD 里的 normal/curvature 字段**——实测发现
`full_map.pcd` 这两个字段全是 0，填了但没算。

算法：
  1. 把 XY 切成 cell，逐格求 z 直方图；某格内多数点落在同一个薄 z 带
     （厚度 ≤ `--plateau-thickness`）且占比 ≥ `--plateau-fraction`，
     就认为该格存在一个水平台面；
  2. 按 z 汇总格数，得到候选高程分区；
  3. 对每个高程做连通域，取最大连通块的外接矩形作为该层边界；
  4. 最大台面面积低于 `--min-zone-area` 时，**判定"未检测到场地"**并
     明确输出 false——不允许把家具/桌面当成平台交差。
"""

from __future__ import annotations

import argparse
import re
import sys
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent.parent

import numpy as np


def load_xyz(path: Path) -> np.ndarray:
    """读 PCD 的 xyz（binary float32 或 ascii），不依赖 pcl/ros。"""
    data = path.read_bytes()
    try:
        i = data.index(b"DATA ")
    except ValueError:
        raise SystemExit(f"{path} 不是合法 PCD")
    header = data[:i].decode("ascii", "ignore")
    n = int(re.search(r"POINTS (\d+)", header).group(1))
    fields = re.search(r"FIELDS (.*)", header).group(1).split()
    if fields[:3] != ["x", "y", "z"]:
        raise SystemExit(f"字段顺序不支持: {fields}")
    body = data[i:].split(b"\n", 1)[1]
    if b"DATA ascii" in data[: i + 20]:
        arr = np.loadtxt(body.decode("ascii", "ignore").splitlines(True)[:n])
        return np.asarray(arr[:, :3], dtype=np.float64)
    raw = np.frombuffer(body, dtype=np.float32)
    return raw[: n * len(fields)].reshape(-1, len(fields))[:, :3].astype(np.float64)


def detect_plateaus(
    xyz: np.ndarray,
    cell: float = 0.25,
    plateau_thickness: float = 0.06,
    plateau_fraction: float = 0.5,
    min_points_per_cell: int = 8,
    z_range: tuple[float, float] = (-0.2, 3.0),
    z_quantum: float = 0.05,
) -> tuple[dict[float, list[tuple[int, int]]], tuple[float, float]]:
    """逐格找水平台面。返回 ({z 电平: [格子...]}, (x0, y0))。

    关键实现细节（踩过两次坑）：
      1. 每个格子用**固定宽度滑窗**统计，而不是自由分箱 —— 点云有噪声（σ≈1 cm），
         自由分箱会把同一个平面拆到相邻几个桶里，占比被腰斩后被阈值滤掉；
      2. z 电平必须量化到**全局**网格，否则同一个平面在不同格子里落到不同桶，
         凑不成连通块。
    """
    m = (xyz[:, 2] > z_range[0]) & (xyz[:, 2] < z_range[1])
    pts = xyz[m]
    if len(pts) == 0:
        return {}, (0.0, 0.0)

    x0, y0 = float(pts[:, 0].min()), float(pts[:, 1].min())
    ix = np.floor((pts[:, 0] - x0) / cell).astype(np.int64)
    iy = np.floor((pts[:, 1] - y0) / cell).astype(np.int64)
    key = ix * 100000 + iy
    order = np.argsort(key, kind="stable")
    key, zs = key[order], pts[order, 2]
    uniq, starts = np.unique(key, return_index=True)
    ends = np.append(starts[1:], len(key))

    half = plateau_thickness / 2.0
    out: dict[float, list[tuple[int, int]]] = defaultdict(list)

    for u, s, e in zip(uniq, starts, ends):
        zz = zs[s:e]
        if len(zz) < min_points_per_cell:
            continue
        # 候选电平：该格点云覆盖到的量化电平
        levels = np.unique(np.round(zz / z_quantum).astype(np.int64))
        best_level, best_count = None, 0
        for lv in levels:
            centre = lv * z_quantum
            cnt = int(np.count_nonzero(np.abs(zz - centre) <= half))
            if cnt > best_count:
                best_level, best_count = lv, cnt
        if best_level is None or best_count / len(zz) < plateau_fraction:
            continue
        zc = round(float(best_level) * z_quantum, 3)
        out[zc].append((int(u // 100000), int(u % 100000)))

    return dict(out), (x0, y0)


def largest_component(cells: list[tuple[int, int]]) -> list[tuple[int, int]]:
    """4 邻接连通域，返回最大的一块。"""
    remaining = set(cells)
    best: list[tuple[int, int]] = []
    while remaining:
        seed = remaining.pop()
        comp = [seed]
        stack = [seed]
        while stack:
            cx, cy = stack.pop()
            for nx, ny in ((cx + 1, cy), (cx - 1, cy), (cx, cy + 1), (cx, cy - 1)):
                if (nx, ny) in remaining:
                    remaining.remove((nx, ny))
                    comp.append((nx, ny))
                    stack.append((nx, ny))
        if len(comp) > len(best):
            best = comp
    return best


def analyse(
    xyz: np.ndarray,
    cell: float = 0.25,
    min_zone_area: float = 9.0,
    max_zones: int = 4,
) -> dict:
    plateaus, (x0, y0) = detect_plateaus(xyz, cell=cell)
    cell_area = cell * cell

    zones = []
    for zc, cells in plateaus.items():
        if len(cells) * cell_area < min_zone_area:
            continue
        comp = largest_component(cells)
        if len(comp) * cell_area < min_zone_area:
            continue
        xs = [c[0] for c in comp]
        ys = [c[1] for c in comp]
        zones.append({
            "z_m": zc,
            "area_m2": round(len(comp) * cell_area, 2),
            "cells": len(comp),
            # 绝对坐标（加回网格原点），否则报出来的是格子索引
            "bbox_m": [
                round(x0 + min(xs) * cell, 2), round(y0 + min(ys) * cell, 2),
                round(x0 + (max(xs) + 1) * cell, 2), round(y0 + (max(ys) + 1) * cell, 2),
            ],
        })

    zones.sort(key=lambda z: -z["area_m2"])
    zones = zones[:max_zones]

    return {
        "field_detected": bool(zones),
        "zones": zones,
        "plateau_count": len(plateaus),
        "params": {"cell_m": cell, "min_zone_area_m2": min_zone_area},
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="从先验点云反推场地摆放（候选）")
    ap.add_argument("pcd", nargs="?", default=str(REPO / "data/prior_maps/pcd/reality/full_map.pcd"))
    ap.add_argument("--cell", type=float, default=0.25)
    ap.add_argument("--min-zone-area", type=float, default=9.0,
                    help="最小台面面积；二层 3x3=9 m²，低于它不可能是平台")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args(argv)

    path = Path(args.pcd)
    if not path.exists():
        print(f"[ERROR] 找不到 {path}", file=sys.stderr)
        return 2

    xyz = load_xyz(path)
    result = analyse(xyz, cell=args.cell, min_zone_area=args.min_zone_area)
    result["source"] = str(path)
    result["points"] = int(len(xyz))

    if args.json:
        import json
        print(json.dumps(result, ensure_ascii=False, indent=2))
    else:
        print(f"点云 {len(xyz)} 点：{path}")
        if not result["field_detected"]:
            print("判定：**未检测到场地**（没有达到面积阈值的水平台面）")
            print("  这不等于是代码坏了——也可能这份点云根本不含比赛场地。")
            return 1
        print(f"判定：检测到 {len(result['zones'])} 个候选高程分区")
        for z in result["zones"]:
            print(f"  z={z['z_m']:.2f} m  面积 {z['area_m2']:.1f} m²  "
                  f"bbox={z['bbox_m']} (格坐标×{args.cell} m)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
