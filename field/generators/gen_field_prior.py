#!/usr/bin/env python3
"""从官方规则常量导出**标称**场地参数。

为什么要这一步：官方规则里已经写死了平台高度、坡道尺寸、台阶尺寸、塔的层数等
标称值（`field/official_reference/rules_v3.yaml`，72 个常量）。之前把这些和
「场地在 map 里的实际摆放」混为一谈，导致误判成"尺寸未知"。这里把两者分开：

  - **标称几何**（本文件导出）：来自官方规则，与场地摆放无关；
  - **场地摆放**（`field/field_geometry.yaml`）：origin/bounds/塔位坐标，
    必须实测或由先验点云对齐得到。

派生量一律**算出来**，不手抄，避免规则改了以后两份数字打架。

另外做一致性检查：官方常量之间存在需要人工确认的组合（例如台阶级数 × 单级
高度 与 平台高度 是否吻合）。这类不一致**不能悄悄补齐**，必须以告警形式暴露。
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parent.parent.parent
RULES = REPO / "field" / "official_reference" / "rules_v3.yaml"
OUT = REPO / "field" / "field_prior_nominal.yaml"

# 一致性检查的数值容差（米）
TOL = 1e-6


def load_constants(path: Path) -> tuple[dict[str, object], str]:
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    consts: dict[str, object] = {}
    for entry in doc.get("constants", []):
        consts[entry["id"]] = entry.get("value")
    return consts, str(doc.get("revision") or doc.get("rulebook_revision") or "")


def num(consts: dict[str, object], key: str) -> float:
    raw = consts.get(key)
    if raw is None:
        raise KeyError(f"缺少常量 {key}")
    return float(raw)


def build(consts: dict[str, object]) -> tuple[dict, list[str], list[str]]:
    """返回 (标称参数, 一致性告警, 错误)。"""
    warnings: list[str] = []
    errors: list[str] = []

    field_m = num(consts, "FIELD.field_m")
    l1_size = num(consts, "FIELD.l1_size_m")
    l1_h = num(consts, "FIELD.l1_height_m")
    l2_size = num(consts, "FIELD.l2_size_m")
    l2_h = num(consts, "FIELD.l2_height_m")
    ramp_len = num(consts, "FIELD.ramp_length_m")
    ramp_w = num(consts, "FIELD.ramp_width_m")
    ramp_h = num(consts, "FIELD.ramp_height_m")
    tread = num(consts, "FIELD.stair_tread_m")
    rise = num(consts, "FIELD.stair_rise_m")
    count = int(num(consts, "FIELD.stair_count"))
    build_edge = num(consts, "FIELD.build_zone_edge_m")

    # ---- 派生量：算，不抄 ----
    ramp_slope_deg = math.degrees(math.atan2(ramp_h, ramp_len))
    ramp_run_actual = math.hypot(ramp_len, ramp_h)
    stair_total_rise = count * rise
    stair_total_run = count * tread

    # ---- 一致性检查：不吻合就报，不替官方改数 ----
    if abs(ramp_h - l1_h) > TOL:
        warnings.append(
            f"坡道升高 {ramp_h} m 与一层平台高度 {l1_h} m 不一致："
            "坡道可能不通向一层顶面，需要对照官方图纸确认"
        )

    # 台阶可达的高度：官方给的是级数 × 单级升高
    candidates = {
        "地面->一层": l1_h - 0.0,
        "一层->二层": l2_h - l1_h,
    }
    matched = [
        name for name, target in candidates.items()
        if abs(stair_total_rise - target) <= TOL
    ]
    if not matched:
        warnings.append(
            f"台阶总升高 {stair_total_rise:.3f} m（{count} 级 × {rise} m）"
            f"既不等于一层高度 {l1_h} m，也不等于层间高差 {l2_h - l1_h:.3f} m；"
            "级数或单级高度中至少有一个需要对照官方图纸复核"
        )

    if abs(l1_size - l2_size) < TOL:
        warnings.append("一层与二层边长相同，需确认是否把两层的尺寸写混了")

    if field_m < max(l1_size, l2_size):
        errors.append(f"场地边长 {field_m} m 小于平台边长，常量组合不自洽")

    nominal = {
        "provenance": "official_rules_v3",
        "note": "由 gen_field_prior.py 从 rules_v3.yaml 导出，禁止手改；改规则请改官方常量后重新 --emit。",
        "source": str(RULES.relative_to(REPO)),
        "placement": "UNKNOWN",
        "placement_note": (
            "场地在 map 中的位姿（origin/bounds/塔位坐标）不来自官方规则，"
            "必须实测或由先验点云对齐；见 field/field_geometry.yaml"
        ),
        "units": "m",
        "platforms": {
            "ground": {"z_m": 0.0},
            "l1": {"side_m": l1_size, "top_z_m": l1_h, "fence_m": num(consts, "FIELD.l1_fence_m")},
            "l2": {"side_m": l2_size, "top_z_m": l2_h},
        },
        "field": {"side_m": field_m},
        "ramp": {
            "length_m": ramp_len,
            "width_m": ramp_w,
            "height_m": ramp_h,
            "slope_deg": round(ramp_slope_deg, 4),
            "slope_source": "derived: atan2(height_m, length_m)",
            "sign_convention": "正值表示沿坡向上；上坡朝 +x 时为 +",
        },
        "stairs": {
            "count": count,
            "rise_m": rise,
            "tread_m": tread,
            "total_rise_m": round(stair_total_rise, 6),
            "total_run_m": round(stair_total_run, 6),
            "reachable_height": matched[0] if len(matched) == 1 else "UNRESOLVED",
        },
        "tower": {
            "site_count": 8,
            "site_count_source": "赛制固定八塔（validate_field.py TOWER_SITE_IDS）",
        },
        "build_zone": {"edge_m": build_edge},
    }
    return nominal, warnings, errors


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="导出官方标称场地参数")
    ap.add_argument("--emit", action="store_true", help="写入 field/field_prior_nominal.yaml")
    ap.add_argument("--check", action="store_true", help="只做一致性检查")
    args = ap.parse_args(argv)
    if not args.emit and not args.check:
        args.check = True

    consts, revision = load_constants(RULES)
    revision = revision or str(consts.get("RULEBOOK_REVISION_DATE") or "")
    nominal, warnings, errors = build(consts)
    nominal["revision"] = revision

    for w in warnings:
        print(f"[WARN] {w}", file=sys.stderr)
    for e in errors:
        print(f"[ERROR] {e}", file=sys.stderr)

    if args.emit and not errors:
        OUT.write_text(
            "# 标称场地参数（官方规则导出），不是场地摆放\n"
            + yaml.safe_dump(nominal, allow_unicode=True, sort_keys=False),
            encoding="utf-8",
        )
        print(f"已写 {OUT.relative_to(REPO)}")

    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
