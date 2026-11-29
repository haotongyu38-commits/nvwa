"""核心数学的单测。**不需要 ROS、不需要硬件**，直接 `python3 -m pytest` 就能跑。

这些测试刻意覆盖了本方案最危险的失效模式：
* 半径给错时，拟合会给出一个**残差很小但完全错误**的球心（必须靠半径容差挡掉）；
* 点太少时不能返回一个编造的球心；
* 闭合误差必须能被检出，否则"标定完成"是自我宣告。
"""

import numpy as np
import pytest

from nvwa_sphere_calib.sphere_fit import (
    closure_error,
    fit_sphere_4pts,
    inverse,
    kabsch,
    pairwise_rmse,
    quaternion_to_rotation,
    ransac_sphere,
    refine_center_fixed_radius,
    rotation_to_quaternion,
    transform_points,
    compose,
)

R = 0.105  # 五色石 210 mm


def sphere_points(center, radius, n=600, rng=None, hemisphere_only=False):
    """在球面上均匀采点；hemisphere_only 模拟深度相机只看到一半。"""
    rng = np.random.default_rng(rng)
    v = rng.normal(size=(n, 3))
    v /= np.linalg.norm(v, axis=1)[:, None]
    if hemisphere_only:
        v = v[v[:, 2] > 0.15]
        v /= np.linalg.norm(v, axis=1)[:, None]
    return np.asarray(center, dtype=float) + radius * v


def test_sphere_from_4pts_exact():
    c0 = np.array([1.0, -2.0, 3.0])
    pts = sphere_points(c0, R, n=4, rng=1)
    c, r = fit_sphere_4pts(pts)
    assert c is not None
    assert np.allclose(c, c0, atol=1e-9)
    assert r == pytest.approx(R, abs=1e-9)


def test_refine_recovers_center_from_noisy_hemisphere():
    c0 = np.array([0.3, -0.1, 1.7])
    rng = np.random.default_rng(7)
    pts = sphere_points(c0, R, n=400, rng=7, hemisphere_only=True)
    pts = pts + rng.normal(scale=0.003, size=pts.shape)   # 3 mm 噪声
    c, rmse, sigma = refine_center_fixed_radius(pts, c0 + np.array([0.05, -0.04, 0.03]), R)
    assert np.linalg.norm(c - c0) < 0.01, f"球心误差过大: {np.linalg.norm(c - c0):.4f} m"
    assert rmse < 0.01
    assert sigma is not None and np.all(sigma > 0)


def test_ransac_finds_sphere_among_plane_clutter():
    """一半是球面点、一半是地板点：必须仍然找到球。"""
    c0 = np.array([0.5, 0.2, 2.0])
    rng = np.random.default_rng(11)
    ball = sphere_points(c0, R, n=300, rng=11)
    ball = ball + rng.normal(scale=0.003, size=ball.shape)
    floor = np.column_stack([
        rng.uniform(-1, 2, 300),
        rng.uniform(-1, 1, 300),
        np.full(300, c0[2] - R - 0.35),        # 球下方的一块地板
    ])
    floor = floor + rng.normal(scale=0.003, size=floor.shape)
    pts = np.vstack([ball, floor])

    res = ransac_sphere(pts, R, tol=0.012, iterations=800, seed=3, min_inliers=60)
    assert res.ok, res.reason
    assert np.linalg.norm(np.asarray(res.center) - c0) < 0.012
    assert res.inlier_count >= 250


def test_wrong_radius_is_rejected_not_silently_accepted():
    """半径给到 2 倍时，绝不能返回一个"残差很小"的假球心。"""
    c0 = np.array([0.4, 0.0, 1.5])
    rng = np.random.default_rng(5)
    pts = sphere_points(c0, R, n=500, rng=5)
    pts = pts + rng.normal(scale=0.002, size=pts.shape)

    good = ransac_sphere(pts, R, tol=0.010, iterations=500, seed=1)
    assert good.ok
    assert np.linalg.norm(np.asarray(good.center) - c0) < 0.008

    bad = ransac_sphere(pts, 2 * R, tol=0.010, iterations=500, seed=1)
    assert not bad.ok, "半径给错时必须失败，不能返回假球心"


def test_too_few_points_refuses():
    res = ransac_sphere(np.zeros((5, 3)), R, min_inliers=20)
    assert not res.ok
    assert "太少" in res.reason


def test_kabsch_recovers_known_transform():
    rng = np.random.default_rng(21)
    src = rng.uniform(-1, 1, size=(12, 3))
    ang = np.radians(23.0)
    axis = np.array([0.0, 0.0, 1.0])
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    rot_true = np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K
    t_true = np.array([0.4, -0.25, 1.1])
    dst = src @ rot_true.T + t_true

    sol = kabsch(src, dst)
    assert np.allclose(sol["rotation"], rot_true, atol=1e-9)
    assert np.allclose(sol["translation"], t_true, atol=1e-9)
    assert sol["rmse"] < 1e-9
    assert sol["scale"] == pytest.approx(1.0)


def test_kabsch_needs_three_points():
    with pytest.raises(ValueError):
        kabsch(np.zeros((2, 3)), np.zeros((2, 3)))


def test_quaternion_roundtrip():
    rng = np.random.default_rng(3)
    a = rng.normal(size=(3, 3))
    q, _ = np.linalg.qr(a)
    if np.linalg.det(q) < 0:
        q[:, 0] *= -1
    assert np.allclose(quaternion_to_rotation(rotation_to_quaternion(q)), q, atol=1e-9)


def test_compose_and_inverse_are_consistent():
    rng = np.random.default_rng(33)
    src = rng.uniform(-1, 1, size=(10, 3))
    sol = kabsch(src, src @ np.eye(3).T + np.array([0.1, 0.2, 0.3]))
    ident = compose(sol, inverse(sol))
    assert np.allclose(ident["rotation"], np.eye(3), atol=1e-12)
    assert np.allclose(ident["translation"], np.zeros(3), atol=1e-12)


def test_end_to_end_sphere_calibration_recovers_extrinsic():
    """完整链路：两个坐标系各看同一串球位置 → 解出两者之间的刚体变换。

    这是本包真正要交付的能力。用 6 次摆放（3 是最少，6 才有冗余做验证）。
    """
    rng = np.random.default_rng(2024)

    # 世界系里 12 个球位（模拟人手动摆球，跨度 ~1.5 m，不共面）。
    # 6 组是数学下限附近，误差会被放大；12 组更接近实际流程。
    placements_world = np.array([
        [1.2, -0.4, 0.6],
        [1.6, 0.1, 0.5],
        [1.0, 0.5, 0.8],
        [1.4, -0.2, 0.9],
        [1.8, 0.3, 0.4],
        [1.1, -0.6, 0.7],
        [1.5, 0.6, 0.6],
        [0.9, -0.1, 0.5],
        [1.7, -0.5, 0.8],
        [1.3, 0.4, 1.0],
        [1.9, 0.0, 0.7],
        [1.0, 0.2, 0.4],
    ])

    # 两个传感器相对世界系的真值变换
    ang = np.radians(-37.0)
    axis = np.array([0.0, 1.0, 0.0])
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    rot_aw = np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K
    t_aw = np.array([0.31, -0.12, 0.85])
    t_world_from_a = {"rotation": rot_aw, "translation": t_aw}

    ang2 = np.radians(64.0)
    axis2 = np.array([1.0, 0.0, 0.0])
    K2 = np.array([[0, -axis2[2], axis2[1]], [axis2[2], 0, -axis2[0]], [-axis2[1], axis2[0], 0]])
    rot_bw = np.eye(3) + np.sin(ang2) * K2 + (1 - np.cos(ang2)) * K2 @ K2
    t_bw = np.array([-0.22, 0.47, 1.05])
    t_world_from_b = {"rotation": rot_bw, "translation": t_bw}

    # 每个球位：从两个传感器坐标系各自"观测"，并加 5 mm 级别的观测噪声
    a_pts, b_pts = [], []
    for p_w in placements_world:
        a_pts.append(transform_points(inverse(t_world_from_a), [p_w])[0])
        b_pts.append(transform_points(inverse(t_world_from_b), [p_w])[0])
    n_pl = len(placements_world)
    a_pts = np.array(a_pts) + rng.normal(scale=0.003, size=(n_pl, 3))
    b_pts = np.array(b_pts) + rng.normal(scale=0.003, size=(n_pl, 3))

    # 解 T_a←b：把 b 系的点变到 a 系
    sol = kabsch(b_pts, a_pts)
    assert sol["rmse"] < 0.02, f"RMSE 过大: {sol['rmse']:.4f} m"

    # 与真值比对（相对误差在噪声量级）
    # compose(X←Y, Y←Z) = X←Z，所以 T_a←b = (a←world) ∘ (world←b)
    t_a_from_b_true = compose(inverse(t_world_from_a), t_world_from_b)
    assert np.allclose(sol["rotation"], t_a_from_b_true["rotation"], atol=0.02)
    assert np.allclose(sol["translation"], t_a_from_b_true["translation"], atol=0.02)

    # 尺度必须接近 1；明显偏离说明数据有问题而不是"该乘个系数"
    assert sol["scale"] == pytest.approx(1.0, abs=0.05)

    # 预测残差统计
    assert pairwise_rmse(sol, b_pts, a_pts) < 0.02


def test_closure_error_detects_inconsistent_triple():
    """三个传感器闭合检查：一致时≈0，被篡改时必须报错。"""
    rng = np.random.default_rng(99)
    src = rng.uniform(-1, 1, size=(8, 3))
    ident = {"rotation": np.eye(3), "translation": np.zeros(3)}

    t_ab = kabsch(src, src + np.array([0.1, 0.0, 0.0]))
    t_bc = kabsch(src, src + np.array([0.0, 0.2, 0.0]))
    t_ca = kabsch(src, src - np.array([0.1, 0.2, 0.0]))

    te, re, _ = closure_error(t_ab, t_bc, t_ca)
    assert te < 1e-9 and re < 1e-6

    bad = kabsch(src, src - np.array([0.1, 0.2, 0.03]))  # 故意错 3 cm
    te2, _, _ = closure_error(t_ab, t_bc, bad)
    assert te2 > 0.02, "闭合误差没检出 3 cm 的错误"
