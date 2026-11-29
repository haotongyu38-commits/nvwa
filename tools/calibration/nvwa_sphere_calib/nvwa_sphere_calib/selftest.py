#!/usr/bin/env python3
"""合成自检：不需要硬件、不需要 ROS，直接验证整条链路与输出格式。

它做什么
--------
1. 造一个"真值"场景：一个世界系、三台传感器、若干次球摆放；
2. 按真值把球心变换到各传感器坐标系，加上与真实噪声量级相当的观测误差；
3. 写出与 ``sphere_observer`` **完全相同格式**的 JSON；
4. 调用 ``sphere_calib_solve`` 求解；
5. 把解出来的外参与真值比对，打印误差表。

为什么值得跑
------------
它证明的是"算法与 IO 格式正确"，**不证明你的传感器和实际噪声就是这样**。
真机标定后请用 ``sphere_calib_solve`` 输出里的留一预测误差做验收，
那个数才是实的。

用法::

    python3 -m nvwa_sphere_calib.selftest
    python3 -m nvwa_sphere_calib.selftest --placements 15 --noise-mm 5 --clutter
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile

import numpy as np

from nvwa_sphere_calib.sphere_fit import compose, inverse, kabsch, transform_points

R = 0.105


def rot(axis, deg):
    a = np.radians(deg)
    v = np.asarray(axis, dtype=float)
    v = v / np.linalg.norm(v)
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k


def make_scene(n_placements, noise_m, rng_seed=7):
    """返回 (placements_world, {name: T_world←sensor})。"""
    rng = np.random.default_rng(rng_seed)
    # 球位分布在 ~1.2 m 立体范围内，刻意不共面（否则旋转不可观）
    base = np.array([1.3, 0.0, 0.7])
    pts = []
    while len(pts) < n_placements:
        p = base + rng.uniform([-0.45, -0.5, -0.3], [0.45, 0.5, 0.3])
        pts.append(p)
    pts = np.array(pts)

    truth = {
        "lidar": {"rotation": rot([0, 0, 1], 12.0),
                  "translation": np.array([0.05, 0.09, 0.44])},
        "head": {"rotation": rot([1, 0, 0], -63.0) @ rot([0, 0, 1], 41.0),
                 "translation": np.array([-0.18, 0.22, 1.02])},
        "wrist": {"rotation": rot([0, 1, 0], 88.0) @ rot([0, 0, 1], -25.0),
                  "translation": np.array([0.31, -0.42, 0.66])},
    }
    return pts, truth


def build_observations(placements_world, truth, noise_m, rng_seed=11):
    rng = np.random.default_rng(rng_seed)
    names = list(truth.keys())
    placements = []
    for i, p_w in enumerate(placements_world):
        centers, detection = {}, {}
        for name in names:
            t_sensor_from_world = inverse(truth[name])       # T_sensor←world
            c = transform_points(t_sensor_from_world, [p_w])[0]
            c = c + rng.normal(scale=noise_m, size=3)
            centers[name] = [float(v) for v in c]
            detection[name] = {
                "ok": True, "reason": "",
                "inlier_count": int(rng.integers(120, 400)),
                "inlier_ratio": float(rng.uniform(0.3, 0.8)),
                "rmse_m": float(abs(rng.normal(scale=noise_m / 2))),
                "center": centers[name],
                "radius_m": R,
                "frame": f"{name}_frame",
                "points": int(rng.integers(300, 2000)),
            }
        placements.append({
            "index": i + 1, "trigger": "synthetic", "stamp_wall": 0.0,
            "radius_m": R, "centers": centers, "detection": detection,
        })
    return {
        "schema": "nvwa_sphere_calib/1",
        "sphere_radius_m": R,
        "sensor_names": names,
        "frames": {n: f"{n}_frame" for n in names},
        "placement_count": len(placements),
        "placements": placements,
        "note": "synthetic（selftest 生成）",
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description="球靶标定合成自检")
    ap.add_argument("--placements", type=int, default=12)
    ap.add_argument("--noise-mm", type=float, default=4.0)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--keep", action="store_true", help="保留临时 JSON 供检查")
    args = ap.parse_args(argv)

    noise_m = args.noise_mm / 1000.0
    print("=" * 72)
    print(f"合成自检：{args.placements} 次摆放，球心观测噪声 {args.noise_mm:.1f} mm")
    print("=" * 72)

    placements_world, truth = make_scene(args.placements, noise_m, args.seed)
    obs = build_observations(placements_world, truth, noise_m, rng_seed=args.seed + 4)

    tmpdir = tempfile.mkdtemp(prefix="sphere_calib_selftest_")
    obs_path = os.path.join(tmpdir, "observations.json")
    out_path = os.path.join(tmpdir, "result.yaml")
    with open(obs_path, "w", encoding="utf-8") as fh:
        json.dump(obs, fh, ensure_ascii=False, indent=2)
    print(f"观测文件: {obs_path}")

    from nvwa_sphere_calib import solve as solve_mod
    rc = solve_mod.main([obs_path, "--reference", "lidar", "--out", out_path])
    if rc not in (0, 1):
        print(f"\n✗ 求解器异常退出 rc={rc}")
        return rc

    # 与真值比对
    print("\n" + "=" * 72)
    print("与合成真值比对（这才是自检的意义）")
    print("=" * 72)
    print(f"{'传感器':<10}{'平移误差 (mm)':>16}{'旋转误差 (°)':>16}")
    print("-" * 72)
    worst_t = worst_r = 0.0
    for name, t_ws in truth.items():
        if name == "lidar":
            continue
        # 真值：T_lidar←name = (lidar←world) ∘ (world←name)
        t_true = compose(inverse(truth["lidar"]), t_ws)
        t_pred = compose(inverse(t_ws), truth["lidar"])   # 占位，下面用解出的值覆盖
        # 从结果文件读回
        try:
            import yaml
            res = yaml.safe_load(open(out_path, encoding="utf-8"))
        except Exception:
            res = json.load(open(out_path, encoding="utf-8"))
        entry = res["transforms"][name]
        t_pred = {
            "rotation": np.array([[0.0] * 3] * 3),
            "translation": np.array(entry["translation"], dtype=float),
        }
        from nvwa_sphere_calib.sphere_fit import quaternion_to_rotation as q2r
        t_pred["rotation"] = q2r(np.array(entry["rotation"], dtype=float))
        dt = float(np.linalg.norm(t_pred["translation"] - t_true["translation"])) * 1000.0
        rr = t_pred["rotation"] @ t_true["rotation"].T
        ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(rr) - 1.0) / 2.0))))
        worst_t, worst_r = max(worst_t, dt), max(worst_r, ang)
        print(f"{name:<10}{dt:>16.1f}{ang:>16.2f}")

    print("-" * 72)
    # 观测噪声 4mm、12 组，平移误差应当在同一量级
    limit_t = max(25.0, args.noise_mm * 6)
    limit_r = max(3.0, args.noise_mm * 0.8)
    passed = worst_t <= limit_t and worst_r <= limit_r
    print(f"最大平移误差 {worst_t:.1f} mm (限 {limit_t:.0f})，"
          f"最大旋转误差 {worst_r:.2f}° (限 {limit_r:.1f})")
    print(f"自检结论: {'PASS' if passed else 'FAIL'}")
    print("=" * 72)
    print("注意：这只证明算法与 IO 正确。真机精度以 sphere_calib_solve 的")
    print("      留一预测误差为准，本自检的合成噪声不代表你的实际噪声。")
    if not args.keep:
        for p in (obs_path, out_path):
            try:
                os.remove(p)
            except OSError:
                pass
        try:
            os.rmdir(tmpdir)
        except OSError:
            pass
    else:
        print(f"临时文件保留在: {tmpdir}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
