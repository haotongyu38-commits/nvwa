"""从点云反推场地摆放的回归测试。

用合成点云证明算法路径正确；**不**用它证明真实场地精度。
真实 `full_map.pcd` 的结论是"未检测到场地"，见 docs/lidar/FIELD_PRIOR.md。
"""

from __future__ import annotations

import importlib.util
import os
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
MOD = REPO / "field" / "generators" / "derive_placement_from_pcd.py"


def _load():
    spec = importlib.util.spec_from_file_location("derive_placement", MOD)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def mod():
    return _load()


def plane(center, size, z, n=4000, thickness=0.01, rng=None):
    """在 z 高度生成一块 size×size 的水平面点。"""
    rng = rng or np.random.default_rng(0)
    xy = rng.uniform(-size / 2, size / 2, size=(n, 2)) + np.asarray(center)
    zz = z + rng.normal(0, thickness, n)
    return np.column_stack([xy, zz])


def test_detects_single_plateau(mod):
    cloud = plane((0, 0), 5.0, 0.6)
    res = mod.analyse(cloud, cell=0.25, min_zone_area=2.0)
    assert res["field_detected"]
    assert res["zones"][0]["z_m"] == pytest.approx(0.6, abs=0.05)
    # 5×5 的台面应检出接近 25 m²
    assert 15 < res["zones"][0]["area_m2"] < 30


def test_detects_stacked_platforms(mod):
    """地面上叠着两层平台：三层都要被检出，不能只留最高的。"""
    rng = np.random.default_rng(1)
    cloud = np.vstack([
        plane((0, 0), 11.0, 0.0, n=20000, rng=rng),   # 地面
        plane((0, 0), 6.0, 0.6, n=12000, rng=rng),   # 一层
        plane((0, 0), 3.0, 0.9, n=6000, rng=rng),    # 二层
    ])
    res = mod.analyse(cloud, cell=0.25, min_zone_area=2.0, max_zones=5)
    by_z = {round(z["z_m"], 1): z for z in res["zones"]}
    assert 0.0 in by_z, f"地面没检出: {sorted(by_z)}"
    assert 0.6 in by_z, f"一层没检出: {sorted(by_z)}"
    assert 0.9 in by_z, f"二层没检出: {sorted(by_z)}"

    # 外接矩形应还原出官方的 6 m / 3 m 边长（格 0.25 m，容差一格）
    def side(z):
        x1, y1, x2, y2 = z["bbox_m"]
        return x2 - x1, y2 - y1

    for z, expect in ((0.6, 6.0), (0.9, 3.0)):
        sx, sy = side(by_z[z])
        assert sx == pytest.approx(expect, abs=0.26), f"z={z} 边长 x={sx}"
        assert sy == pytest.approx(expect, abs=0.26), f"z={z} 边长 y={sy}"


def test_tilted_surface_is_not_a_plateau(mod):
    """斜坡不能被当成水平台面（否则高程分区会被坡道污染）。"""
    rng = np.random.default_rng(2)
    x = rng.uniform(-2, 2, 8000)
    y = rng.uniform(-0.5, 0.5, 8000)
    z = 0.6 * (x + 2) / 4.0          # 沿 x 从 0 升到 0.6
    res = mod.analyse(np.column_stack([x, y, z]), cell=0.25, min_zone_area=2.0)
    # 斜坡每个 cell 内 z 跨度约 3.7 cm（0.25 m × 0.15 斜率），
    # 仍在薄带阈值内 —— 这里只要求"不会整体被当成 z=0.6 的 36 m² 台面"
    for zone in res["zones"]:
        assert zone["area_m2"] < 20.0, f"斜坡被误判成大台面: {zone}"


def test_min_area_threshold_rejects_small_blobs(mod):
    """小于面积阈值的桌面/家具不许充当地面。"""
    rng = np.random.default_rng(3)
    cloud = np.vstack([plane(c, 1.0, 0.0, n=500, rng=rng) for c in
                       [(-8, -8), (0, 0), (8, 8), (-8, 8), (8, -8)]])
    res = mod.analyse(cloud, cell=0.25, min_zone_area=2.0)
    assert not res["field_detected"], "分散的小台面不该被拼成场地"


@pytest.mark.skipif(
    os.environ.get("NVWA_TEST_PRIOR_PCD") != "1",
    reason="示例点云不是比赛场地（见 docs/lidar/FIELD_PRIOR.md），默认跳过；"
           "拿到真场地扫描后设 NVWA_TEST_PRIOR_PCD=1 再跑",
)
def test_real_map_reports_no_field(mod):
    """示例点云（pb2025 上游样本，非比赛场地）应如实报"未检测到场地"。

    注意：这条不是"验证场地摆放"，因为这份数据里根本没有场地。
    它的价值只是证明工具不会在非场地数据上硬凑出一块场地。
    """
    pcd = REPO / "data/prior_maps/pcd/reality/full_map.pcd"
    if not pcd.exists():
        pytest.skip("先验点云未就位（data/prior_maps 被 gitignore）")
    xyz = mod.load_xyz(pcd)
    # 二层平台 3x3 = 9 m²，是最小的合法台面；达不到就不可能是场地
    res = mod.analyse(xyz, cell=0.25, min_zone_area=9.0)
    assert not res["field_detected"], (
        "如果这里失败，说明先验图里确实存在大块水平台面，"
        "需要人工确认它是不是比赛场地"
    )
    # 即使放宽阈值，也不允许在 0.6 / 0.9 这两个平台高度附近出现台面
    loose = mod.analyse(xyz, cell=0.25, min_zone_area=2.0, max_zones=8)
    near_platform = [z for z in loose["zones"]
                     if abs(z["z_m"] - 0.6) < 0.1 or abs(z["z_m"] - 0.9) < 0.1]
    assert not near_platform, f"在平台高度附近检出可疑台面: {near_platform}"
