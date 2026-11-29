#!/usr/bin/env python3
"""球靶联合标定：求解器（离线 CLI）。

输入是 ``sphere_observer`` 写出的 JSON，输出是各传感器之间的刚体变换 + 一份
诚实的精度报告。

用法
----
    # 最简单的用法：以第一台传感器为参考
    python3 -m nvwa_sphere_calib.solve observations.json

    # 指定参考系、写 YAML、剔除离群摆放
    python3 -m nvwa_sphere_calib.solve observations.json \\
        --reference lidar --out calib_result.yaml --reject-outliers 0.02

为什么要"留一验证"
------------------
只用同一批数据解出来的 RMSE 会系统性偏乐观（自由度被吃掉了）。本工具默认做
留一交叉验证：依次拿掉一组摆放、用其余解算、再预测被拿掉的那组，报告预测误差。
**这个数才是你该写进验收文档的精度。**
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from pathlib import Path

import numpy as np

from nvwa_sphere_calib.sphere_fit import (
    closure_error,
    inverse,
    kabsch,
    pairwise_rmse,
    rotation_to_quaternion,
    transform_points,
)


def load(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    schema = data.get("schema", "")
    if not schema.startswith("nvwa_sphere_calib/"):
        raise SystemExit(f"不是本工具的输出文件（schema={schema!r}）")
    placements = data.get("placements") or []
    names = data.get("sensor_names") or []
    if len(placements) < 2:
        raise SystemExit(f"只有 {len(placements)} 组摆放，至少要 2 组")
    if len(names) < 2:
        raise SystemExit("传感器少于 2 台")

    # 只保留所有传感器都有有效球心的摆放
    used, dropped = [], 0
    for p in placements:
        c = p.get("centers") or {}
        if all(n in c and len(c[n]) == 3 for n in names):
            used.append(p)
        else:
            dropped += 1
    if len(used) < 2:
        raise SystemExit(f"完整摆放只有 {len(used)} 组，至少要 2 组")
    return data, names, used, dropped


def centers_matrix(placements, name):
    return np.array([p["centers"][name] for p in placements], dtype=float)


def solve_pair(src_pts, dst_pts):
    """解 T_dst←src，并给出逐点残差。"""
    sol = kabsch(src_pts, dst_pts)
    pred = transform_points(sol, src_pts)
    per = np.linalg.norm(pred - dst_pts, axis=1)
    return sol, per


def reject_outliers(src_pts, dst_pts, threshold_m, min_keep=3):
    """迭代剔除残差最大的摆放，直到最大残差 <= 阈值或只剩 min_keep 组。"""
    keep = np.ones(src_pts.shape[0], dtype=bool)
    removed = []
    while True:
        idx = np.flatnonzero(keep)
        if idx.size <= min_keep:
            break
        sol, per = solve_pair(src_pts[idx], dst_pts[idx])
        worst_local = int(np.argmax(per))
        if per[worst_local] <= threshold_m:
            break
        worst = int(idx[worst_local])
        keep[worst] = False
        removed.append((worst, float(per[worst_local])))
    return keep, removed


def leave_one_out(src_pts, dst_pts):
    """留一交叉验证：预测被拿掉的那一组，返回各次预测误差。"""
    n = src_pts.shape[0]
    if n < 4:
        return None
    errs = []
    for i in range(n):
        mask = np.ones(n, dtype=bool)
        mask[i] = False
        sol = kabsch(src_pts[mask], dst_pts[mask])
        pred = transform_points(sol, src_pts[i:i + 1])[0]
        errs.append(float(np.linalg.norm(pred - dst_pts[i])))
    return np.array(errs)


def pct_summary(v):
    if v is None or len(v) == 0:
        return "n/a"
    a = np.sort(np.asarray(v, dtype=float)) * 1000.0  # mm
    return (f"P50={a[len(a)//2]:.1f}mm  P95={a[min(len(a)-1, math.ceil(0.95*len(a))-1)]:.1f}mm  "
            f"max={a[-1]:.1f}mm")


def transforms_to_reference(names, centers, reference, loo=True):
    """解出每台传感器相对 reference 的变换（T_ref←sensor）。"""
    ref_pts = centers[reference]
    out = {}
    for name in names:
        if name == reference:
            out[name] = {
                "rotation": np.eye(3), "translation": np.zeros(3),
                "scale": 1.0, "rmse": 0.0, "n": int(ref_pts.shape[0]),
            }
            continue
        pts = centers[name]
        sol, per = solve_pair(pts, ref_pts)
        entry = dict(sol)
        entry["per_placement_m"] = per.tolist()
        if loo:
            e = leave_one_out(pts, ref_pts)
            entry["loo_m"] = None if e is None else e.tolist()
        out[name] = entry
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="球靶联合标定求解器")
    ap.add_argument("observations", help="sphere_observer 写出的 JSON")
    ap.add_argument("--reference", default=None,
                    help="参考传感器名；默认用第一台")
    ap.add_argument("--out", default="sphere_calib_result.yaml",
                    help="输出 YAML 路径")
    ap.add_argument("--reject-outliers", type=float, default=None, metavar="M",
                    help="残差超过该值（米）的摆放会被剔除，例如 0.02")
    ap.add_argument("--no-loo", action="store_true", help="跳过留一交叉验证")
    ap.add_argument("--require-closure-m", type=float, default=0.02,
                    help="闭合误差超过该值（米）视为失败，默认 0.02")
    ap.add_argument("--require-rmse-m", type=float, default=0.015,
                    help="成对 RMSE 超过该值（米）视为失败，默认 0.015")
    ap.add_argument("--json", action="store_true", help="额外打印机器可读摘要")
    args = ap.parse_args(argv)

    data, names, placements, dropped = load(args.observations)
    reference = args.reference or names[0]
    if reference not in names:
        raise SystemExit(f"--reference {reference!r} 不在传感器列表 {names}")

    radius = float(data.get("sphere_radius_m", float("nan")))
    frames = data.get("frames") or {}

    print("=" * 72)
    print("球靶联合标定求解")
    print("=" * 72)
    print(f"球半径      : {radius:.4f} m （直径 {radius*2000:.1f} mm）")
    print(f"传感器      : {', '.join(names)}")
    print(f"参考传感器  : {reference}")
    print(f"总摆放      : {len(placements) + dropped} 组，可用 {len(placements)} 组"
          + (f"，丢弃 {dropped} 组不完整" if dropped else ""))

    centers = {n: centers_matrix(placements, n) for n in names}
    used_mask = np.ones(len(placements), dtype=bool)
    rejected = []

    if args.reject_outliers is not None:
        # 以参考传感器为基准，逐对剔除后取并集
        print(f"\n离群剔除    : 阈值 {args.reject_outliers*1000:.0f} mm")
        drop = np.zeros(len(placements), dtype=bool)
        for name in names:
            if name == reference:
                continue
            keep, removed = reject_outliers(centers[name], centers[reference],
                                            args.reject_outliers)
            drop |= ~keep
            for idx, res in removed:
                rejected.append((idx, name, res))
        if drop.any():
            for idx in np.flatnonzero(drop):
                print(f"  剔除第 {placements[idx].get('index', idx+1)} 组摆放")
            used_mask = ~drop
            placements = [p for p, k in zip(placements, used_mask) if k]
            centers = {n: centers_matrix(placements, n) for n in names}
        else:
            print("  没有超阈值的摆放")

    n_used = len(placements)
    if n_used < 3:
        print(f"\n✗ 剔除后只剩 {n_used} 组，无法给出有意义的统计。请补采数据。")
        return 2

    tf = transforms_to_reference(names, centers, reference, loo=not args.no_loo)

    print("\n" + "-" * 72)
    print(f"{'传感器':<16}{'帧名':<28}{'RMSE':>10}  {'留一预测误差':>0}")
    print("-" * 72)
    ok = True
    for name in names:
        e = tf[name]
        frame = frames.get(name) or "(未知)"
        rmse_mm = e["rmse"] * 1000.0
        loo = e.get("loo_m")
        loo_txt = pct_summary(loo) if loo else "(样本不足)"
        bad = "" if (name == reference or e["rmse"] <= args.require_rmse_m) else "  ← 超阈"
        if bad:
            ok = False
        print(f"{name:<16}{frame:<28}{rmse_mm:>8.1f}mm  {loo_txt}{bad}")

    # 闭合检验：三台及以上时才有意义。
    #
    # ⚠️ 这里必须对**每一对独立拟合**，不能用 transforms_to_reference 推出来的值：
    # 那些值共享同一个参考系，绕一圈复合在代数上恒等于单位阵，闭合误差永远是 0，
    # 是个假的自检。每对独立拟合后，三边来自互相独立的观测子集，
    # 闭合误差才真正反映"三台传感器是否自洽"。
    closure_rows = []
    if len(names) >= 3:
        print("\n" + "-" * 72)
        print("闭合检验（每一对独立拟合后绕一圈复合，理想 = 单位阵）")
        print("-" * 72)
        pair_tf = {}
        for a, b in itertools.combinations(names, 2):
            pair_tf[(a, b)] = kabsch(centers[b], centers[a])   # T_a←b
        for a, b, c in itertools.combinations(names, 3):
            t_ab = pair_tf[(a, b)]              # T_a←b
            t_bc = pair_tf[(b, c)]              # T_b←c
            # 闭合环要 T_a←b ∘ T_b←c ∘ T_c←a，最后一项是 c←a，必须取逆
            t_ca = inverse(pair_tf[(a, c)])     # T_c←a
            te, re, _ = closure_error(t_ab, t_bc, t_ca)
            status = "OK" if te <= args.require_closure_m else "超阈"
            if te > args.require_closure_m:
                ok = False
            closure_rows.append({"triple": [a, b, c], "translation_m": te,
                                 "rotation_deg": re, "ok": te <= args.require_closure_m})
            print(f"{a} → {b} → {c}: 平移 {te*1000:7.1f} mm  旋转 {re:6.2f}°   [{status}]")

    # 输出 YAML
    out = {
        "schema": "nvwa_sphere_calib/result/1",
        "source_observations": str(Path(args.observations).resolve()),
        "sphere_radius_m": radius,
        "reference_sensor": reference,
        "sensor_names": names,
        "frames": frames,
        "placement_count_total": len(placements) + dropped,
        "placement_count_used": n_used,
        "transforms": {},
        "closure": closure_rows,
        "acceptance": {
            "require_pairwise_rmse_m": args.require_rmse_m,
            "require_closure_m": args.require_closure_m,
            "residual_threshold_m": args.reject_outliers,
            "passed": bool(ok),
        },
        "note": ("translation/rotation 表示 T_parent←child：把 child 坐标系下的点"
                 "变换到 parent 坐标系。四元数为 xyzw。"
                 "本文件由离线工具生成，未在实机上做动作级验证。"),
    }
    for name in names:
        if name == reference:
            continue
        e = tf[name]
        q = rotation_to_quaternion(e["rotation"])
        loo = e.get("loo_m")
        out["transforms"][name] = {
            "parent_frame": frames.get(reference) or reference,
            "child_frame": frames.get(name) or name,
            "parent_sensor": reference,
            "child_sensor": name,
            "translation": [float(v) for v in np.asarray(e["translation"])],
            "rotation": [float(v) for v in q],
            "scale": float(e["scale"]),
            "rmse_m": float(e["rmse"]),
            "loo_p50_m": (float(np.median(loo)) if loo else None),
            "loo_p95_m": (float(np.sort(loo)[min(len(loo)-1, math.ceil(0.95*len(loo))-1)])
                          if loo else None),
            "loo_max_m": (float(np.max(loo)) if loo else None),
            "samples": int(e["n"]),
        }

    out_path = Path(args.out)
    try:
        import yaml
        out_path.write_text(yaml.safe_dump(out, allow_unicode=True, sort_keys=False),
                            encoding="utf-8")
    except ImportError:
        out_path = out_path.with_suffix(".json")
        out_path.write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")

    print("\n" + "=" * 72)
    print(f"结果已写入: {out_path.resolve()}")
    print(f"验收结论  : {'PASS' if ok else 'FAIL'} "
          f"(成对 RMSE <= {args.require_rmse_m*1000:.0f}mm, "
          f"闭合 <= {args.require_closure_m*1000:.0f}mm)")
    print("=" * 72)
    print("提醒：这是几何自洽性验收，不等于实机动作精度。"
          "\n      上机后仍需按 docs 的现场检验条款复核（重投影、遮挡、腕部运动）。")

    if args.json:
        print(json.dumps({
            "passed": bool(ok),
            "reference": reference,
            "placement_used": n_used,
            "transforms": {k: {"rmse_m": v["rmse_m"], "loo_p95_m": v["loo_p95_m"]}
                           for k, v in out["transforms"].items()},
            "closure": closure_rows,
        }, ensure_ascii=False))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
