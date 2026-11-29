"""求解器的端到端测试（不需要 ROS、不需要硬件）。

重点锁住两条曾经写错过的逻辑：
1. **闭合检验必须用每一对独立拟合的结果**。若三个变换都从同一参考系推导，
   复合恒等，闭合误差永远 0 —— 那是个假自检。
2. **闭合环的第三项必须是 T_c←a**。写成 T_a←c 会得到"看起来像失败但其实
   组合错了"的巨大误差（实测约 1225 mm / 171°）。
"""

import json

import numpy as np
import pytest

from nvwa_sphere_calib import solve as solve_mod
from nvwa_sphere_calib.selftest import build_observations, make_scene


def _write_obs(tmp_path, n=12, noise_m=0.004, seed=7, name="obs.json"):
    pts, truth = make_scene(n, noise_m, seed)
    obs = build_observations(pts, truth, noise_m, rng_seed=seed + 4)
    p = tmp_path / name
    p.write_text(json.dumps(obs, ensure_ascii=False), encoding="utf-8")
    return p, truth, obs


def _read_result(path):
    try:
        import yaml
        return yaml.safe_load(path.read_text(encoding="utf-8"))
    except ImportError:
        return json.loads(path.read_text(encoding="utf-8"))


def test_solver_recovers_translation_and_rotation(tmp_path, capsys):
    obs_path, truth, _ = _write_obs(tmp_path)
    out = tmp_path / "r.yaml"
    rc = solve_mod.main([str(obs_path), "--reference", "lidar", "--out", str(out)])
    capsys.readouterr()
    assert rc == 0, "干净数据必须通过"

    res = _read_result(out)
    from nvwa_sphere_calib.sphere_fit import compose, inverse, quaternion_to_rotation

    for name in ("head", "wrist"):
        t_true = compose(inverse(truth["lidar"]), truth[name])
        entry = res["transforms"][name]
        rot = quaternion_to_rotation(np.array(entry["rotation"]))
        dt = np.linalg.norm(np.array(entry["translation"]) - t_true["translation"])
        assert dt < 0.025, f"{name} 平移误差 {dt*1000:.1f} mm 过大"
        rr = rot @ t_true["rotation"].T
        ang = np.degrees(np.arccos(np.clip((np.trace(rr) - 1) / 2, -1, 1)))
        assert ang < 3.0, f"{name} 旋转误差 {ang:.2f}° 过大"

    assert res["acceptance"]["passed"] is True
    assert res["transforms"]["head"]["samples"] >= 10


def test_transforms_are_to_reference_frame(tmp_path, capsys):
    """YAML 里的变换语义必须是 T_parent←child，且能被用于变换点。"""
    obs_path, truth, obs = _write_obs(tmp_path)
    out = tmp_path / "r.yaml"
    solve_mod.main([str(obs_path), "--reference", "lidar", "--out", str(out)])
    capsys.readouterr()
    res = _read_result(out)

    from nvwa_sphere_calib.sphere_fit import quaternion_to_rotation, transform_points

    centers_lidar = np.array([p["centers"]["lidar"] for p in obs["placements"]])
    centers_head = np.array([p["centers"]["head"] for p in obs["placements"]])
    e = res["transforms"]["head"]
    t = {"rotation": quaternion_to_rotation(np.array(e["rotation"])),
         "translation": np.array(e["translation"])}
    pred = transform_points(t, centers_head)
    err = np.linalg.norm(pred - centers_lidar, axis=1)
    assert np.max(err) < 0.05, "用输出的变换把 head 点变到 lidar 系后应当重合"


def test_closure_is_meaningful_not_trivially_identity(tmp_path, capsys):
    """干净数据闭合误差接近 0；非刚性地篡改一台后必须显著变大。

    如果闭合检查是"从同一参考系推导"，第二个断言会失败——正是这个测试的意义。
    """
    obs_path, _, obs = _write_obs(tmp_path)

    clean_out = tmp_path / "clean.yaml"
    solve_mod.main([str(obs_path), "--reference", "lidar", "--out", str(clean_out)])
    capsys.readouterr()
    clean = _read_result(clean_out)
    assert clean["closure"], "三台传感器必须产生闭合检验行"
    clean_err = clean["closure"][0]["translation_m"]
    assert clean_err < 0.02, f"干净数据闭合误差 {clean_err*1000:.1f} mm 太大"

    # 非刚性污染：把 wrist 的某几次摆放整体挪 5 cm（改变几何，不是刚体变换）
    bad = json.loads(obs_path.read_text(encoding="utf-8"))
    for i in (2, 5, 9):
        c = bad["placements"][i]["centers"]["wrist"]
        bad["placements"][i]["centers"]["wrist"] = [c[0] + 0.05, c[1], c[2]]
    bad_path = tmp_path / "bad.json"
    bad_path.write_text(json.dumps(bad, ensure_ascii=False), encoding="utf-8")

    bad_out = tmp_path / "bad.yaml"
    rc = solve_mod.main([str(bad_path), "--reference", "lidar", "--out", str(bad_out)])
    capsys.readouterr()
    bad_res = _read_result(bad_out)
    bad_err = bad_res["closure"][0]["translation_m"]
    assert bad_err > 3 * max(clean_err, 1e-4), (
        f"闭合检查没能检出非刚性污染（clean={clean_err*1000:.1f}mm, "
        f"bad={bad_err*1000:.1f}mm）——说明它不是真正的独立自检")
    assert rc == 1, "闭合超阈时求解器必须返回非 0"


def test_outlier_rejection_drops_bad_placement(tmp_path, capsys):
    obs_path, _, obs = _write_obs(tmp_path)
    bad = json.loads(obs_path.read_text(encoding="utf-8"))
    # 只污染一次摆放 → 应当被剔除，而不是把整份标定带偏
    c = bad["placements"][4]["centers"]["head"]
    bad["placements"][4]["centers"]["head"] = [c[0] + 0.08, c[1] - 0.06, c[2]]
    bad_path = tmp_path / "bad.json"
    bad_path.write_text(json.dumps(bad, ensure_ascii=False), encoding="utf-8")

    out = tmp_path / "r.yaml"
    solve_mod.main([str(bad_path), "--reference", "lidar", "--out", str(out),
                    "--reject-outliers", "0.02"])
    printed = capsys.readouterr().out
    assert "剔除第 5 组摆放" in printed, f"没有剔除污染的摆放；输出:\n{printed}"
    res = _read_result(out)
    assert res["placement_count_used"] == len(obs["placements"]) - 1


def test_requires_at_least_two_placements(tmp_path):
    obs_path, _, obs = _write_obs(tmp_path, n=1)
    with pytest.raises(SystemExit):
        solve_mod.load(str(obs_path))


def test_rejects_foreign_schema(tmp_path):
    p = tmp_path / "x.json"
    p.write_text(json.dumps({"schema": "something/else", "placements": [], "sensor_names": []}),
                 encoding="utf-8")
    with pytest.raises(SystemExit):
        solve_mod.load(str(p))


def test_scale_stays_near_one(tmp_path, capsys):
    """真实几何没有尺度差；明显偏离 1 必须能看出来。"""
    obs_path, _, _ = _write_obs(tmp_path)
    out = tmp_path / "r.yaml"
    solve_mod.main([str(obs_path), "--reference", "lidar", "--out", str(out)])
    capsys.readouterr()
    res = _read_result(out)
    for name, e in res["transforms"].items():
        assert abs(e["scale"] - 1.0) < 0.05, f"{name} scale={e['scale']:.3f} 异常"
