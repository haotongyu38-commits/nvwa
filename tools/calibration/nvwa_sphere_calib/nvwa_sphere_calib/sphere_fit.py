"""球靶联合标定的核心数学。**本模块不依赖 ROS，可单独 import 与单测。**

设计前提（三条，决定了整个算法形状）
-----------------------------------
1. 靶是**已知半径的球**（五色石 210 mm → R = 0.105 m）。半径已知把「球面拟合」
   从 4 自由度（cx,cy,cz,R）降成 3 自由度（cx,cy,cz），稀疏点云下稳定得多。
2. 三台传感器（2 台深度相机 + 1 台 MID360）**都是 3D 传感器**，所以标定是
   纯 3D-3D 配准：同一次摆放，各传感器给出同一个物理球心的 3D 坐标，
   多摆几次就得到多组对应点，用 Kabsch/Umeyama 解刚体变换。
   **不需要任何像素级边缘匹配**——这是本方案相对「雷达+单目」最大的便宜。
3. 主动式深度相机与激光雷达在球面上的点都只是**球面的一部分**（半球或球冠）。
   部分球面仍然完全约束球心（3 个独立约束），但会因为点分布集中而放大噪声，
   所以必须报 inlier_ratio 与球心协方差，不能只报一个数字。

刻意不做的事
------------
* 不自动猜球半径。半径必须由调用方给出；错半径会让拟合收敛到错误的球心，
  而且**残差看起来依然很小**（这是本方案最危险的失效模式）。
* 不在 inlier 太少时"凑"一个结果。返回 None 比返回一个假球心好。
"""

from __future__ import annotations

import numpy as np

__all__ = [
    "RansacSphereResult",
    "fit_sphere_4pts",
    "refine_center_fixed_radius",
    "ransac_sphere",
    "kabsch",
    "compose",
    "inverse",
    "rotation_to_quaternion",
    "quaternion_to_rotation",
    "transform_points",
    "pairwise_rmse",
    "closure_error",
]


class RansacSphereResult:
    """一次球面拟合的结果。失败时 ``ok=False``，其余字段无意义。"""

    __slots__ = (
        "ok",
        "center",
        "radius",
        "inlier_count",
        "inlier_ratio",
        "rmse",
        "reason",
        "center_sigma_m",
    )

    def __init__(self, ok, center=None, radius=None, inlier_count=0,
                 inlier_ratio=0.0, rmse=float("nan"), reason="", center_sigma_m=None):
        self.ok = ok
        self.center = center
        self.radius = radius
        self.inlier_count = inlier_count
        self.inlier_ratio = inlier_ratio
        self.rmse = rmse
        self.reason = reason
        self.center_sigma_m = center_sigma_m

    def __repr__(self):
        if not self.ok:
            return f"RansacSphereResult(ok=False, reason={self.reason!r})"
        c = np.asarray(self.center)
        return (f"RansacSphereResult(ok=True, center={c.round(4).tolist()}, "
                f"r={self.radius:.4f}, inliers={self.inlier_count}, "
                f"ratio={self.inlier_ratio:.2f}, rmse={self.rmse:.4f} m)")

    def as_dict(self):
        out = {
            "ok": bool(self.ok),
            "reason": self.reason,
            "inlier_count": int(self.inlier_count),
            "inlier_ratio": float(self.inlier_ratio),
            "rmse_m": float(self.rmse),
        }
        if self.ok:
            out["center"] = np.asarray(self.center, dtype=float).tolist()
            out["radius_m"] = float(self.radius)
            if self.center_sigma_m is not None:
                out["center_sigma_m"] = np.asarray(self.center_sigma_m, dtype=float).tolist()
        return out


def _sphere_from_4pts(p):
    """过 4 点的球（自由半径）。退化时返回 (None, None)。"""
    p1 = p[0]
    A = 2.0 * (p[1:] - p1)
    b = np.sum(p[1:] ** 2, axis=1) - np.sum(p1 ** 2)
    try:
        c, *_ = np.linalg.lstsq(A, b, rcond=None)
    except np.linalg.LinAlgError:
        return None, None
    if not np.all(np.isfinite(c)):
        return None, None
    r = float(np.mean(np.linalg.norm(p - c, axis=1)))
    return c, r


def fit_sphere_4pts(points):
    """公开入口：过 4 点的球（自由半径）。返回 ``(center, radius)`` 或 ``(None, None)``。

    只在 RANSAC 内部当粗解用；对外请用 :func:`ransac_sphere`。
    """
    p = np.asarray(points, dtype=float)
    if p.ndim != 2 or p.shape[0] < 4 or p.shape[1] != 3:
        raise ValueError("fit_sphere_4pts 需要至少 4 个 (3,) 点")
    return _sphere_from_4pts(p[:4])


def refine_center_fixed_radius(points, center0, radius, iterations=12, tol=1e-10):
    """**固定半径**的球心最小二乘（Gauss-Newton）。

    最小化 sum_i ( ||p_i - c|| - R )^2。相比自由半径拟合，已知 R 时这一步能
    显著压制稀疏点云带来的球心漂移，因为 R 不再可以吸收误差。

    返回 (center, rmse, center_sigma)。center_sigma 由 J^T J 的逆估计，
    是球心在该坐标系下的 1-sigma（米），用于判断本次摆放是否可信。
    """
    c = np.asarray(center0, dtype=float).copy()
    pts = np.asarray(points, dtype=float)
    sigma = None
    rmse = float("nan")
    for _ in range(max(1, iterations)):
        d = pts - c
        dist = np.linalg.norm(d, axis=1)
        valid = dist > 1e-9
        if not np.any(valid):
            return c, float("nan"), sigma
        res = dist[valid] - radius
        jac = -d[valid] / dist[valid][:, None]      # d(res)/dc
        jtj = jac.T @ jac
        jtr = jac.T @ res
        try:
            step = np.linalg.solve(jtj + 1e-12 * np.eye(3), -jtr)
        except np.linalg.LinAlgError:
            break
        c = c + step
        rmse = float(np.sqrt(np.mean(res ** 2)))
        if np.linalg.norm(step) < tol:
            break
    # 最后一次的协方差（用残差尺度，不做额外阻尼）
    d = pts - c
    dist = np.linalg.norm(d, axis=1)
    valid = dist > 1e-9
    if np.count_nonzero(valid) >= 4:
        res = dist[valid] - radius
        jac = -d[valid] / dist[valid][:, None]
        jtj = jac.T @ jac
        n = max(1, np.count_nonzero(valid) - 3)
        s2 = float(np.sum(res ** 2) / n)
        try:
            cov = np.linalg.inv(jtj + 1e-12 * np.eye(3)) * s2
            sigma = np.sqrt(np.clip(np.diag(cov), 0.0, None))
        except np.linalg.LinAlgError:
            sigma = None
        rmse = float(np.sqrt(np.mean(res ** 2)))
    return c, rmse, sigma


def ransac_sphere(points, radius, *, tol=0.015, iterations=600, seed=0,
                  min_inliers=20, min_inlier_ratio=0.25,
                  radius_tolerance_ratio=0.25, max_point_span_m=None):
    """从一堆 3D 点里找**已知半径**的球。

    参数
    ----
    points : (N,3) 点云。可以是一帧，也可以是累积多帧。
    radius : 球的真实半径（米）。**必须给对**。
    tol : 点到理想球面的距离容差（米），决定什么算内点。
    radius_tolerance_ratio : 自由半径粗拟合的半径必须落在
        ``radius * (1 ± radius_tolerance_ratio)`` 内，才进入内点统计。
        这一步是为了让"地板""墙面"这类平面结构几乎不可能被当成球。
    max_point_span_m : 若给出，先把点云按包围盒裁掉明显过大的范围，
        避免整帧点云参与 RANSAC 造成随机采样命中率过低。

    返回 :class:`RansacSphereResult`
    """
    pts = np.asarray(points, dtype=float)
    if pts.ndim != 2 or pts.shape[1] != 3:
        return RansacSphereResult(False, reason="点云形状不是 (N,3)")
    finite = np.all(np.isfinite(pts), axis=1)
    pts = pts[finite]
    if max_point_span_m is not None and pts.shape[0] > 0:
        lo = np.median(pts, axis=0) - max_point_span_m
        hi = np.median(pts, axis=0) + max_point_span_m
        keep = np.all((pts >= lo) & (pts <= hi), axis=1)
        pts = pts[keep]
    n = pts.shape[0]
    if n < max(4, min_inliers):
        return RansacSphereResult(False, reason=f"有效点太少 ({n} < {max(4, min_inliers)})")

    r_lo = radius * (1.0 - radius_tolerance_ratio)
    r_hi = radius * (1.0 + radius_tolerance_ratio)
    rng = np.random.default_rng(seed)

    best_mask = None
    best_count = -1
    best_c = None
    best_r = None
    # 用整数索引抽样，避免一次性生成超大随机矩阵
    for _ in range(max(1, iterations)):
        idx = rng.choice(n, size=4, replace=False)
        c, r = _sphere_from_4pts(pts[idx])
        if c is None or not (r_lo <= r <= r_hi):
            continue
        dist = np.linalg.norm(pts - c, axis=1)
        mask = np.abs(dist - radius) <= tol
        cnt = int(np.count_nonzero(mask))
        if cnt > best_count:
            best_count, best_mask, best_c, best_r = cnt, mask, c, r

    if best_mask is None or best_count < min_inliers:
        return RansacSphereResult(
            False,
            reason=f"没有找到半径 {radius:.4f} m 的球 (最好内点 {max(0, best_count)})",
        )
    ratio = best_count / n
    if ratio < min_inlier_ratio:
        return RansacSphereResult(
            False,
            reason=f"内点比例过低 ({ratio:.2f} < {min_inlier_ratio:.2f})",
        )

    center, rmse, sigma = refine_center_fixed_radius(pts[best_mask], best_c, radius)
    # 用精修后的球心重算内点（精修可能让内点集合变化）
    dist = np.linalg.norm(pts - center, axis=1)
    mask = np.abs(dist - radius) <= tol
    cnt = int(np.count_nonzero(mask))
    if cnt >= min_inliers:
        center, rmse, sigma = refine_center_fixed_radius(pts[mask], center, radius)
        ratio = cnt / n
    else:
        mask = best_mask
        cnt = best_count
    return RansacSphereResult(
        True,
        center=center,
        radius=radius,
        inlier_count=cnt,
        inlier_ratio=ratio,
        rmse=rmse,
        center_sigma_m=sigma,
        reason="",
    )


def kabsch(src, dst, *, with_scale=False):
    """求刚体变换 T 使得 ``dst ≈ R @ src + t``。

    参数
    ----
    src, dst : (N,3) 对应点，第 i 行是同一个物理点在两个坐标系里的坐标。
    with_scale : 为 True 时同时估计尺度（Umeyama）。本仓库的标定**不应该**
        有尺度差（都是米、都是真实几何），所以默认 False；如果你发现
        scale 明显偏离 1，说明数据有问题，而不是"该乘个系数"。

    返回 dict: ``rotation``(3x3), ``translation``(3,), ``scale``(float),
    ``rmse``(m), ``n``(int)
    """
    a = np.asarray(src, dtype=float)
    b = np.asarray(dst, dtype=float)
    if a.shape != b.shape or a.ndim != 2 or a.shape[1] != 3:
        raise ValueError("src/dst 必须是同形状 (N,3)")
    n = a.shape[0]
    if n < 3:
        raise ValueError(f"刚体变换至少需要 3 组对应点，实际 {n} 组")

    ca = a.mean(axis=0)
    cb = b.mean(axis=0)
    x = a - ca
    y = b - cb
    h = x.T @ y
    u, s, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    if d == 0:
        d = 1.0
    rot = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    scale = 1.0
    if with_scale:
        var_a = np.sum(x ** 2)
        scale = float(np.sum(s * np.array([1.0, 1.0, d])) / var_a) if var_a > 0 else 1.0
    trans = cb - scale * (rot @ ca)
    pred = scale * (a @ rot.T) + trans
    rmse = float(np.sqrt(np.mean(np.sum((pred - b) ** 2, axis=1))))
    return {
        "rotation": rot,
        "translation": trans,
        "scale": scale,
        "rmse": rmse,
        "n": n,
    }


def compose(t_ab, t_bc):
    """T_ac = T_ab ∘ T_bc。输入/输出均为 dict(rotation, translation)。"""
    ra = np.asarray(t_ab["rotation"], dtype=float)
    ta = np.asarray(t_ab["translation"], dtype=float)
    rb = np.asarray(t_bc["rotation"], dtype=float)
    tb = np.asarray(t_bc["translation"], dtype=float)
    return {"rotation": ra @ rb, "translation": ra @ tb + ta}


def inverse(t_ab):
    """T_ba = inverse(T_ab)。"""
    r = np.asarray(t_ab["rotation"], dtype=float)
    t = np.asarray(t_ab["translation"], dtype=float)
    rt = r.T
    return {"rotation": rt, "translation": -rt @ t}


def rotation_to_quaternion(rot):
    """3x3 旋转矩阵 → (x, y, z, w)，符合 ROS/tf2 的 xyzw 顺序。"""
    m = np.asarray(rot, dtype=float)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=float)
    nrm = np.linalg.norm(q)
    if nrm > 0:
        q /= nrm
    return q


def quaternion_to_rotation(q):
    """(x, y, z, w) → 3x3 旋转矩阵。"""
    x, y, z, w = np.asarray(q, dtype=float)
    n = x * x + y * y + z * z + w * w
    if n <= 0:
        raise ValueError("四元数模长为 0")
    s = 2.0 / n
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)],
    ])


def transform_points(t, points):
    """用 dict(rotation, translation) 变换 (N,3) 点。"""
    r = np.asarray(t["rotation"], dtype=float)
    tr = np.asarray(t["translation"], dtype=float)
    p = np.asarray(points, dtype=float)
    return p @ r.T + tr


def pairwise_rmse(t, src, dst):
    """把 src 用 t 变过去，与 dst 的 RMSE（米）。"""
    pred = transform_points(t, src)
    return float(np.sqrt(np.mean(np.sum((pred - np.asarray(dst, dtype=float)) ** 2, axis=1))))


def closure_error(t_ab, t_bc, t_ca):
    """闭合误差：三个变换绕一圈复合，理想应为单位阵。

    返回 (translation_error_m, rotation_error_deg, T_cycle)。
    **这是三传感器相对两传感器独有的自检手段**，也是本包最重要的一条验收判据。
    """
    cyc = compose(compose(t_ab, t_bc), t_ca)
    rot = np.asarray(cyc["rotation"], dtype=float)
    tr = np.asarray(cyc["translation"], dtype=float)
    trans_err = float(np.linalg.norm(tr))
    cosang = (np.trace(rot) - 1.0) / 2.0
    ang = float(np.degrees(np.arccos(np.clip(cosang, -1.0, 1.0))))
    return trans_err, ang, cyc
