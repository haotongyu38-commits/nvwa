#!/usr/bin/env python3
"""场地先验配置（field/field_geometry.yaml）的严格校验器。

为什么需要它：定位与八塔世界模型**都**依赖同一份场地先验。这份配置一旦
"半填"（比如八个塔位只填了六个、origin 忘了写），两个模块会各自用默认值
跑出互相矛盾的结果，而这种错误在赛场上表现为"车开到错的地方"，很难现场定位。

所以这里的策略是 **fail-closed**：
  * 结构/类型/数值非法  -> 错误（ERROR），必须修
  * 填了但语义不完整     -> 错误（例如 tower_sites 只填 7 个）
  * 整段留空             -> 允许，但状态标记为 UNKNOWN，且**禁止下游当已知用**

刻意不做的事：**不提供任何默认场地尺寸**。场地尺寸只能来自官方图纸或实测，
校验器只判断"你填的东西自洽不自洽"，不替你编数据。

用法：
    python3 field/generators/validate_field.py            # 人类可读报告
    python3 field/generators/validate_field.py --json     # 机器可读
    python3 field/generators/validate_field.py --strict   # 未填全即失败（CI/发车前）
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass, field as dc_field
from pathlib import Path
from typing import Any

import yaml

REPO = Path(__file__).resolve().parent.parent.parent
DEFAULT_PATH = REPO / "field" / "field_geometry.yaml"

# 八塔：赛制固定八个塔位，编号 1..8（0 或 9 一律视为配错）
TOWER_SITE_IDS = frozenset(range(1, 9))

# 每段的字段说明；新增字段先加到这里，校验器才会认。
SECTION_FIELDS: dict[str, tuple[str, ...]] = {
    "elevation_zones": ("id", "min_z_m", "max_z_m", "polygon"),
    "step_edges": ("id", "p1", "p2", "rise_m"),
    "ramp_planes": ("id", "polygon", "slope_deg"),
    "tower_sites": ("site_id", "xy"),
    "green_polygons": ("id", "polygon"),
    "pillars": ("id", "xy", "radius_m"),
    "topological_edges": ("from_zone", "to_zone", "kind"),
}

REQUIRED_SCALARS = ("frame_id", "resolution_m", "origin_xy")


@dataclass
class Report:
    errors: list[str] = dc_field(default_factory=list)
    missing: list[str] = dc_field(default_factory=list)
    warnings: list[str] = dc_field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.errors

    @property
    def complete(self) -> bool:
        return self.ok and not self.missing

    def status(self) -> str:
        """三态：INVALID / UNKNOWN / KNOWN。

        只有 KNOWN 才允许下游把场地先验当作观测事实使用。
        """
        if not self.ok:
            return "INVALID"
        if self.missing:
            return "UNKNOWN"
        return "KNOWN"


def _finite(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _check_point(value: Any, where: str, rep: Report) -> None:
    if not (isinstance(value, (list, tuple)) and len(value) == 2):
        rep.errors.append(f"{where}: 需要 [x, y]，实际 {value!r}")
        return
    if not all(_finite(v) for v in value):
        rep.errors.append(f"{where}: 坐标含 NaN/Inf 或非数字 -> {value!r}")


def _check_polygon(value: Any, where: str, rep: Report, *, minimum: int = 3) -> None:
    if not isinstance(value, (list, tuple)):
        rep.errors.append(f"{where}: 需要点列，实际 {type(value).__name__}")
        return
    if value and len(value) < minimum:
        rep.errors.append(f"{where}: 多边形至少 {minimum} 个点，实际 {len(value)}")
    prev: Any = None
    for i, pt in enumerate(value):
        _check_point(pt, f"{where}[{i}]", rep)
        if pt == prev:
            rep.errors.append(f"{where}[{i}]: 与前一点重复")
        prev = pt
    if value and value[0] != value[-1]:
        # 不做隐式闭合：要么显式闭合，要么让消费者知道它是开口的
        rep.warnings.append(f"{where}: 首尾点不同（未显式闭合）")


def _require_keys(item: Any, keys: tuple[str, ...], where: str, rep: Report) -> bool:
    if not isinstance(item, dict):
        rep.errors.append(f"{where}: 需要映射，实际 {type(item).__name__}")
        return False
    missing = [k for k in keys if k not in item]
    if missing:
        rep.errors.append(f"{where}: 缺字段 {missing}")
        return False
    return True


def _check_unique_ids(items: list[Any], key: str, where: str, rep: Report) -> None:
    seen: set[Any] = set()
    for i, item in enumerate(items):
        if not isinstance(item, dict) or key not in item:
            continue
        ident = item[key]
        if ident in seen:
            rep.errors.append(f"{where}[{i}]: {key}={ident!r} 重复")
        seen.add(ident)


def validate(doc: Any) -> Report:
    rep = Report()
    if not isinstance(doc, dict):
        rep.errors.append(f"根节点必须是映射，实际 {type(doc).__name__}")
        return rep

    frame_id = doc.get("frame_id")
    if not isinstance(frame_id, str) or not frame_id.strip():
        rep.errors.append(f"frame_id 必须是非空字符串，实际 {frame_id!r}")

    res = doc.get("resolution_m")
    if not _finite(res) or res <= 0:
        rep.errors.append(f"resolution_m 必须是正数，实际 {res!r}")

    origin = doc.get("origin_xy")
    if origin is None:
        rep.missing.append("origin_xy（地图原点未标定）")
    else:
        _check_point(origin, "origin_xy", rep)

    for section in ("bounds_polygon",):
        value = doc.get(section)
        if value is None or value == []:
            rep.missing.append(f"{section}（场地边界未填）")
        else:
            _check_polygon(value, section, rep)

    # ---- 分层区域 ----
    zones = doc.get("elevation_zones") or []
    if not zones:
        rep.missing.append("elevation_zones（没有高度分区，定位无法判断在哪一层）")
    if not isinstance(zones, list):
        rep.errors.append("elevation_zones 必须是列表")
        zones = []
    for i, z in enumerate(zones):
        where = f"elevation_zones[{i}]"
        if not _require_keys(z, SECTION_FIELDS["elevation_zones"], where, rep):
            continue
        lo, hi = z.get("min_z_m"), z.get("max_z_m")
        if not _finite(lo) or not _finite(hi):
            rep.errors.append(f"{where}: min_z_m/max_z_m 必须是有限数")
        elif lo >= hi:
            rep.errors.append(f"{where}: min_z_m({lo}) 必须小于 max_z_m({hi})")
        _check_polygon(z.get("polygon"), f"{where}.polygon", rep)
    _check_unique_ids(zones, "id", "elevation_zones", rep)

    # ---- 台阶 ----
    steps = doc.get("step_edges") or []
    if not steps:
        rep.missing.append("step_edges（没有台阶信息，Nav2 无法判断可通行性）")
    for i, s in enumerate(steps or []):
        where = f"step_edges[{i}]"
        if not _require_keys(s, SECTION_FIELDS["step_edges"], where, rep):
            continue
        _check_point(s.get("p1"), f"{where}.p1", rep)
        _check_point(s.get("p2"), f"{where}.p2", rep)
        p1, p2 = s.get("p1"), s.get("p2")
        if isinstance(p1, list) and isinstance(p2, list) and p1 == p2:
            rep.errors.append(f"{where}: p1 与 p2 相同，边长为零")
        rise = s.get("rise_m")
        if not _finite(rise):
            rep.errors.append(f"{where}: rise_m 必须是有限数（下台阶用负数）")
    _check_unique_ids(steps or [], "id", "step_edges", rep)

    # ---- 坡道 ----
    ramps = doc.get("ramp_planes") or []
    if ramps:
        for i, r in enumerate(ramps):
            where = f"ramp_planes[{i}]"
            if not _require_keys(r, SECTION_FIELDS["ramp_planes"], where, rep):
                continue
            _check_polygon(r.get("polygon"), f"{where}.polygon", rep)
            slope = r.get("slope_deg")
            if not _finite(slope) or abs(slope) >= 90:
                rep.errors.append(f"{where}: slope_deg 必须在 (-90, 90)，实际 {slope!r}")
        _check_unique_ids(ramps, "id", "ramp_planes", rep)
    else:
        rep.missing.append("ramp_planes（没有坡道信息）")

    # ---- 八塔 ----
    sites = doc.get("tower_sites") or []
    if not sites:
        rep.missing.append("tower_sites（八个塔位坐标未填）")
    else:
        ids: list[int] = []
        for i, t in enumerate(sites):
            where = f"tower_sites[{i}]"
            if not _require_keys(t, SECTION_FIELDS["tower_sites"], where, rep):
                continue
            sid = t.get("site_id")
            if not isinstance(sid, int) or isinstance(sid, bool) or sid not in TOWER_SITE_IDS:
                rep.errors.append(f"{where}: site_id 必须是 1..8 的整数，实际 {sid!r}")
            else:
                ids.append(sid)
            _check_point(t.get("xy"), f"{where}.xy", rep)
        if len(sites) != 8:
            rep.errors.append(f"tower_sites 必须正好 8 个（赛制八个塔位），实际 {len(sites)}")
        if len(ids) != len(set(ids)):
            rep.errors.append("tower_sites 的 site_id 有重复")
        elif ids and set(ids) != set(TOWER_SITE_IDS):
            rep.errors.append(f"tower_sites 的 site_id 必须正好覆盖 1..8，实际 {sorted(ids)}")

    for section in ("green_polygons", "pillars", "topological_edges"):
        items = doc.get(section) or []
        if not items:
            rep.missing.append(f"{section}")
            continue
        for i, item in enumerate(items):
            where = f"{section}[{i}]"
            if not _require_keys(item, SECTION_FIELDS[section], where, rep):
                continue
            if section == "green_polygons":
                _check_polygon(item.get("polygon"), f"{where}.polygon", rep)
            elif section == "pillars":
                _check_point(item.get("xy"), f"{where}.xy", rep)
                r = item.get("radius_m")
                if not _finite(r) or r <= 0:
                    rep.errors.append(f"{where}: radius_m 必须是正数，实际 {r!r}")
            else:
                for k in ("from_zone", "to_zone", "kind"):
                    if not isinstance(item.get(k), str):
                        rep.errors.append(f"{where}.{k} 必须是字符串")
        if section != "topological_edges":
            _check_unique_ids(items, "id", section, rep)

    unknown = set(doc) - set(REQUIRED_SCALARS) - set(SECTION_FIELDS) - {"bounds_polygon"}
    if unknown:
        rep.warnings.append(f"未识别的键（拼写错误？）: {sorted(unknown)}")

    return rep


def load(path: Path) -> Any:
    with path.open(encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("path", nargs="?", default=str(DEFAULT_PATH))
    ap.add_argument("--json", action="store_true", help="机器可读输出")
    ap.add_argument("--strict", action="store_true",
                    help="未填全也算失败（发车前/CI 用；平时允许留空但状态是 UNKNOWN）")
    args = ap.parse_args(argv)

    path = Path(args.path)
    if not path.is_file():
        print(f"找不到场地配置: {path}", file=sys.stderr)
        return 2

    rep = validate(load(path))
    status = rep.status()

    if args.json:
        print(json.dumps({
            "path": str(path),
            "status": status,
            "errors": rep.errors,
            "missing": rep.missing,
            "warnings": rep.warnings,
        }, ensure_ascii=False, indent=2))
    else:
        print(f"场地配置: {path}")
        print(f"状态: {status}")
        if rep.errors:
            print("\n错误（必须修）：")
            for e in rep.errors:
                print(f"  ✗ {e}")
        if rep.missing:
            print("\n未填（下游只能当 UNKNOWN，禁止当已知事实）：")
            for m in rep.missing:
                print(f"  · {m}")
        if rep.warnings:
            print("\n提示：")
            for w in rep.warnings:
                print(f"  ! {w}")
        if status == "KNOWN":
            print("\n全部字段齐备且自洽。")

    if not rep.ok:
        return 1
    if args.strict and not rep.complete:
        print("--strict：场地配置未填全，拒绝放行", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
