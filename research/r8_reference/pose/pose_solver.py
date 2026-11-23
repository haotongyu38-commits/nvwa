#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R8 6D 位姿求解：可见角点多解枚举 + 深度证伪 + 可信度分级

设计原则
--------
**"数学上能解" ≠ "测量可靠"。** 本模块的职责不是任何情况下都凑出一个 XYZ+角度，
而是在证据不足时明确地输出 UNKNOWN，并把原因写进 reasons 里。

几条硬规则（对应 docs/keypoint_pose_spec.md）：

1. **只有 v>=1 的音点参与求解**（v=0 是"看不见/不敢猜"，坐标是 0 0 0，必须排除）。
2. **点数决定方法，不决定"尽力而为"**：
   - 6~8 点 → 多解枚举 + 精修，最高 FULL
   - 4~5 点 → 多解枚举，最高 PARTIAL
   - 3 点 → OpenCV 的 solvePnP / P3P **最少要 4 个点**（第 4 点用于校验），
     所以 3 点走"深度抬升 + Kabsch 绝对定向"；**没有可用深度 → UNKNOWN**
   - 0~2 点 → 不求解，UNKNOWN
3. **纯色方块绕竖直轴 90° 对称**，所以 yaw 永远只报等价类代表元 + 等价集，
   不假装唯一。几何模块只给等价集，收窄到唯一是颜色/标志物模块的事。
4. **平面 4 点存在镜像二义性（IPPE 两解）**，这与 yaw 对称性是不同的歧义，
   分开报。两解重投影差小于 margin 且深度也分不开 → UNKNOWN。
5. **深度是证伪器**：纯色方块在"点数少 + 小角度"下能解出重投影很小、但沿光轴
   整体缩放错位的位姿——重投影误差对此不敏感，只有深度能揭出来。

本模块不依赖 ROS，只依赖 numpy + OpenCV，便于离线单测与回放。
"""

from __future__ import annotations

import itertools
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

# --------------------------------------------------------------------------- #
# 物体模型
# --------------------------------------------------------------------------- #
BLOCK350_EDGE_M = 0.350   # 塔基 / 中段
TOP200_EDGE_M = 0.200     # 塔顶

#: 绕竖直轴的对称等价步长（正方形截面：yaw 只有 mod 90° 的意义）
SQUARE_SYMMETRY_DEG = 90.0

FULL, PARTIAL, UNKNOWN = "FULL", "PARTIAL", "UNKNOWN"


def cube_corners(edge_m: float) -> np.ndarray:
    """8 个角点的物体坐标 (8,3)，原点在**底面中心**，+Z 朝上。

    编号与 docs/keypoint_pose_spec.md 一致：
      0..3 下底面，俯视逆时针：(-x,-y) (+x,-y) (+x,+y) (-x,+y)
      4..7 上顶面，与 0..3 的 xy 一一对应
    """
    h = edge_m / 2.0
    xy = [(-h, -h), (h, -h), (h, h), (-h, h)]
    return np.array([(x, y, 0.0) for (x, y) in xy] + [(x, y, edge_m) for (x, y) in xy],
                    dtype=np.float64)


def cube_normals_and_faces(edge_m: float) -> Dict[str, List[int]]:
    """角点索引与六个面的对应，供"共面判定"和诊断使用。"""
    return {
        "bottom": [0, 1, 2, 3],
        "top": [4, 5, 6, 7],
        "front": [0, 1, 4, 5],   # -Y 面
        "right": [1, 2, 5, 6],   # +X 面
        "back": [2, 3, 6, 7],    # +Y 面
        "left": [0, 3, 4, 7],    # -X 面
    }


# --------------------------------------------------------------------------- #
# 配置与结果
# --------------------------------------------------------------------------- #
@dataclass
class PoseConfig:
    #: 重投影 RMS 上限（像素）。超过则整解作废，不是"加权一下"
    max_rms_px: float = 3.0
    #: 少于这个点数不求解
    min_points: int = 3
    #: 两解重投影 RMS 差小于它 → 视为无法靠重投影区分（镜像二义性）
    ambiguity_margin_px: float = 0.5
    #: 深度残差上限（毫米）。超过则降级
    max_depth_residual_mm: float = 50.0
    #: 两解靠深度区分时，所需的最小深度残差差（毫米）
    depth_separation_mm: float = 20.0
    #: 判定点集共面的最大偏离（米）。单面可见时用于走 IPPE
    planar_tol_m: float = 0.02
    #: PnP 与深度抬升+Kabsch 的一致性阈值（毫米），超限降级
    crosscheck_mm: float = 40.0
    #: 相机系下的"世界向上"方向（OpenCV 相机系：x 右 y 下 z 前）
    up_cam: Tuple[float, float, float] = (0.0, -1.0, 0.0)
    #: 解出后是否用 LM 再精修
    refine: bool = True


@dataclass
class PoseResult:
    status: str = UNKNOWN
    method: str = "NONE"
    used: int = 0
    candidates: int = 0
    rms_px: float = float("nan")
    depth_residual_mm: float = float("nan")
    pnp_vs_depth_delta_mm: float = float("nan")
    t_cam_m: Optional[List[float]] = None
    q_xyzw: Optional[List[float]] = None
    yaw_deg: Optional[float] = None
    symmetry: str = "SQUARE_YAW_90"
    yaw_equivalent_deg: List[float] = field(default_factory=list)
    ambiguous: bool = False
    tilt_deg: float = float("nan")
    reasons: List[str] = field(default_factory=list)

    def as_dict(self) -> Dict[str, Any]:
        out = {
            "status": self.status,
            "method": self.method,
            "used_keypoints": self.used,
            "candidates": self.candidates,
            "rms_px": _round(self.rms_px, 3),
            "depth_residual_mm": _round(self.depth_residual_mm, 1),
            "pnp_vs_depth_delta_mm": _round(self.pnp_vs_depth_delta_mm, 1),
            "t_cam_m": None if self.t_cam_m is None else [_round(v, 4) for v in self.t_cam_m],
            "q_xyzw": None if self.q_xyzw is None else [_round(v, 6) for v in self.q_xyzw],
            "yaw_deg": _round(self.yaw_deg, 2),
            "symmetry": self.symmetry,
            "yaw_equivalent_deg": [_round(v, 2) for v in self.yaw_equivalent_deg],
            "ambiguous": self.ambiguous,
            "tilt_deg": _round(self.tilt_deg, 2),
            "reasons": list(self.reasons),
        }
        return out


def _round(v: float, n: int) -> Optional[float]:
    if v is None or (isinstance(v, float) and (np.isnan(v) or np.isinf(v))):
        return None
    return round(float(v), n)


# --------------------------------------------------------------------------- #
# 基础几何
# --------------------------------------------------------------------------- #
def _quat_xyzw(R: np.ndarray) -> List[float]:
    """旋转矩阵 -> 四元数 (x,y,z,w)，w>=0 便于人读。"""
    m = np.asarray(R, dtype=np.float64)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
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
    q = np.array([x, y, z, w], dtype=np.float64)
    if q[3] < 0:
        q = -q
    return q.tolist()


def _reprojection_rms(obj: np.ndarray, uv: np.ndarray, rvec: np.ndarray, tvec: np.ndarray,
                      K: np.ndarray, dist: np.ndarray) -> float:
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    err = proj.reshape(-1, 2) - uv
    return float(np.sqrt(np.mean(np.sum(err ** 2, axis=1))))


def _is_planar(obj: np.ndarray, tol_m: float) -> bool:
    """点集是否共面：取最小奇异值方向为法向，算点到拟合平面的 RMS 距离。"""
    if len(obj) < 4:
        return True
    c = obj - obj.mean(axis=0)
    try:
        _, _, Vt = np.linalg.svd(c, full_matrices=False)
    except np.linalg.LinAlgError:
        return False
    normal = Vt[2]
    dist = np.abs(c @ normal)
    return bool(float(np.sqrt(np.mean(dist ** 2))) < tol_m)


def kabsch(P: np.ndarray, Q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """绝对定向：求 R,t 使 R@P+t ≈ Q（P 物体系，Q 相机系）。"""
    cP = P.mean(axis=0)
    cQ = Q.mean(axis=0)
    H = (P - cP).T @ (Q - cQ)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    t = cQ - R @ cP
    return R, t


def sample_depth_mm(depth_mm: np.ndarray, uv: np.ndarray, win: int = 2) -> np.ndarray:
    """在投影点邻域取中值深度（毫米），无有效值返回 nan。

    取中值而不是中心像素：角点正好落在棱线/背景边缘上时，单像素极易采到背景
    深度（一个 10 m 的读数就能把残差拉到几米）。邻域中值对这种情况更稳。
    """
    h, w = depth_mm.shape[:2]
    out = np.full(len(uv), np.nan, dtype=np.float64)
    for i, (u, v) in enumerate(uv):
        if not np.isfinite(u) or not np.isfinite(v):
            continue
        ci = int(round(u))
        ri = int(round(v))
        if not (0 <= ci < w and 0 <= ri < h):
            continue
        patch = depth_mm[max(0, ri - win): ri + win + 1, max(0, ci - win): ci + win + 1]
        nz = patch[patch > 0]
        if nz.size:
            out[i] = float(np.median(nz))
    return out


def lift_to_camera(uv: np.ndarray, K: np.ndarray, depth_mm: np.ndarray) -> np.ndarray:
    """像素 + 深度 -> 相机系 3D 点（米）。无效深度返回 nan 行。"""
    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    z = depth_mm / 1000.0
    x = (uv[:, 0] - cx) * z / fx
    y = (uv[:, 1] - cy) * z / fy
    return np.stack([x, y, z], axis=1)


def _yaw_and_tilt(R: np.ndarray, up_cam: Sequence[float]) -> Tuple[float, float, List[float]]:
    """绕竖直轴 yaw（度）+ 倾角（度）+ 90° 等价集。

    口径（写死，不允许调用方自行解释）：
      * `yaw`：物体 **+X 轴**在水平面上的方向，自**相机水平右**起算，
        **俯视逆时针为正**。物体 +X 指向相机右侧 = 0°，指向相机正前方 = +90°。
      * `tilt_deg`：物体 +Z 与相机系下"世界向上"的夹角（0 = 完全竖直）。
      * `yaw_equivalent_deg`：纯色方块绕竖直轴 90° 对称，yaw 只有 mod 90° 的意义，
        这里给出 4 个等价代表。**下游做对齐必须用等价集**，否则会朝"数学正确但物理上
        多转 270°"的方向去转。
    """
    up = np.asarray(up_cam, dtype=np.float64)
    up = up / (np.linalg.norm(up) + 1e-12)

    ex = R[:, 0]                       # 物体 +X 在相机系下的方向
    ez = R[:, 2]                       # 物体 +Z（应朝上）
    tilt = np.degrees(np.arccos(np.clip(np.dot(ez, up), -1.0, 1.0)))

    def horiz(v: np.ndarray) -> Optional[np.ndarray]:
        h = v - np.dot(v, up) * up
        n = np.linalg.norm(h)
        return None if n < 1e-9 else h / n

    right = horiz(np.array([1.0, 0.0, 0.0]))   # 相机水平右
    fwd = horiz(np.array([0.0, 0.0, 1.0]))     # 光轴的水平投影（相机水平前）
    ex_h = horiz(ex)
    if right is None or fwd is None or ex_h is None:
        return float("nan"), float(tilt), []
    # 绕 up 轴的右手旋转把"右"转向"前"，所以这一对分量给出的就是
    # **俯视逆时针**为正的 yaw：物体 +X 指向相机右侧 = 0°，指向正前方 = +90°。
    yaw = np.degrees(np.arctan2(float(np.dot(ex_h, fwd)), float(np.dot(ex_h, right))))
    yaw = (yaw + 180.0) % 360.0 - 180.0
    equiv = [((yaw + k * SQUARE_SYMMETRY_DEG) + 180.0) % 360.0 - 180.0
             for k in range(int(round(360.0 / SQUARE_SYMMETRY_DEG)))]
    return float(yaw), float(tilt), equiv


def _dedupe_solutions(cands: List[Tuple[np.ndarray, np.ndarray]], rot_tol: float = 0.05,
                      trans_tol: float = 0.01) -> List[Tuple[np.ndarray, np.ndarray]]:
    out: List[Tuple[np.ndarray, np.ndarray]] = []
    for rvec, tvec in cands:
        dup = False
        for r2, t2 in out:
            if (np.linalg.norm(rvec - r2) < rot_tol
                    and np.linalg.norm(tvec - t2) < trans_tol):
                dup = True
                break
        if not dup:
            out.append((rvec, tvec))
    return out


def _generic(obj: np.ndarray, uv: np.ndarray, K: np.ndarray, dist: np.ndarray,
             flag: int) -> List[Tuple[np.ndarray, np.ndarray]]:
    try:
        ret = cv2.solvePnPGeneric(obj.reshape(-1, 1, 3), uv.reshape(-1, 1, 2), K, dist,
                                  flags=flag)
    except cv2.error:
        return []
    ok, rvecs, tvecs = ret[0], ret[1], ret[2]
    if not ok:
        return []
    return [(np.asarray(r).reshape(3), np.asarray(t).reshape(3)) for r, t in zip(rvecs, tvecs)]


# --------------------------------------------------------------------------- #
# 主求解
# --------------------------------------------------------------------------- #
def solve_pose(uv: np.ndarray, visibility: np.ndarray, K: np.ndarray, dist: np.ndarray,
               edge_m: float = BLOCK350_EDGE_M,
               depth_mm: Optional[np.ndarray] = None,
               cfg: Optional[PoseConfig] = None) -> PoseResult:
    """从角点观测求 6D 位姿。

    参数
    ----
    uv          : (8,2) 像素坐标；v=0 的位置内容无所谓（通常是 0 0 0），**不参与**求解
    visibility  : (8,)  0/1/2，见规范；>=1 才参与
    K, dist     : 相机内参、畸变（彩色/对齐深度那一套）
    edge_m      : 方块边长（米），350 方块 0.350，塔顶 0.200
    depth_mm    : (H,W) uint16 毫米深度，已对齐到彩色；None 表示无深度
    """
    cfg = cfg or PoseConfig()
    res = PoseResult()

    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    visibility = np.asarray(visibility).reshape(-1)
    if uv.shape[0] != 8 or visibility.shape[0] != 8:
        res.method = "BAD_INPUT"
        res.reasons.append("KEYPOINT_SHAPE_MISMATCH")
        return res

    mask = visibility >= 1
    n = int(mask.sum())
    res.used = n
    if n < cfg.min_points:
        res.method = "INSUFFICIENT"
        res.reasons.append("TOO_FEW_POINTS")
        return res

    obj_all = cube_corners(edge_m)
    obj = obj_all[mask]
    pts = uv[mask]
    planar = _is_planar(obj, cfg.planar_tol_m)

    # ---- 3 点：OpenCV 的 solvePnP/P3P 最少要 4 点，只能靠深度抬升 ----
    if n == 3:
        res.method = "DEPTH_KABSCH_3PT"
        if depth_mm is None:
            res.reasons.append("NO_DEPTH_FOR_3PT")
            return res
        z = sample_depth_mm(depth_mm, pts)
        if not np.all(np.isfinite(z)):
            res.reasons.append("DEPTH_MISSING_AT_KEYPOINT")
            return res
        Q = lift_to_camera(pts, K, z)
        if np.linalg.matrix_rank(obj - obj.mean(axis=0), tol=1e-6) < 2:
            res.reasons.append("DEGENERATE_POINTS")
            return res
        R, t = kabsch(obj, Q)
        rvec = cv2.Rodrigues(R)[0].reshape(3)
        rms = _reprojection_rms(obj, pts, rvec, t, K, dist)
        if rms > cfg.max_rms_px:
            res.rms_px = rms
            res.reasons.append("REPROJECTION_TOO_LARGE")
            return res
        res.rms_px = rms
        _fill_pose(res, R, t, cfg)
        # 3 点仅靠深度，只给 PARTIAL：三角化本身对深度噪声极敏感
        res.status = PARTIAL
        res.method = "DEPTH_KABSCH_3PT"
        return res

    # ---- 4 点及以上：多解枚举 ----
    cands: List[Tuple[np.ndarray, np.ndarray]] = []
    if planar:
        res.method = "PLANAR_IPPE_MULTI"
        cands += _generic(obj, pts, K, dist, cv2.SOLVEPNP_IPPE)
    else:
        res.method = "NONPLANAR_MULTI"
        cands += _generic(obj, pts, K, dist, cv2.SOLVEPNP_EPNP)
        sqpnp = getattr(cv2, "SOLVEPNP_SQPNP", None)
        if sqpnp is not None:
            cands += _generic(obj, pts, K, dist, sqpnp)
        # 4/5 点时用 4 点子集枚举 AP3P，把**镜像解**也找出来再交给深度裁决。
        # 6 点以上非共面的 PnP 是良态的，镜像解通常已被"有点跑到相机后方"筛掉，
        # 再枚举 C(n,4) 个子集只是把耗时从 ~1 ms 拉到 ~10 ms（8 点时 70 个子集），
        # 对"每帧多个物体"是纯浪费。
        if n <= 5:
            for combo in itertools.combinations(range(n), 4):
                cands += _generic(obj[list(combo)], pts[list(combo)], K, dist,
                                  cv2.SOLVEPNP_AP3P)
    cands = _dedupe_solutions(cands)
    res.candidates = len(cands)
    if not cands:
        res.reasons.append("SOLVER_FAILED")
        return res

    # 淘汰：重投影超限、有点跑到相机后面
    scored: List[Tuple[float, np.ndarray, np.ndarray]] = []
    for rvec, tvec in cands:
        cam = (cv2.Rodrigues(rvec)[0] @ obj.T).T + tvec.reshape(1, 3)
        if np.any(cam[:, 2] <= 1e-6):
            continue
        rms = _reprojection_rms(obj, pts, rvec, tvec, K, dist)
        if rms <= cfg.max_rms_px:
            scored.append((rms, rvec, tvec))
    if not scored:
        res.reasons.append("REPROJECTION_TOO_LARGE")
        return res
    scored.sort(key=lambda s: s[0])

    # 深度残差（有深度时才有意义）
    depth_used = depth_mm is not None
    residuals: List[float] = []

    def depth_residual(rvec: np.ndarray, tvec: np.ndarray) -> float:
        if not depth_used:
            return float("nan")
        cam = (cv2.Rodrigues(rvec)[0] @ obj.T).T + tvec.reshape(1, 3)
        z_exp = cam[:, 2] * 1000.0
        z_meas = sample_depth_mm(depth_mm, pts)
        ok = np.isfinite(z_meas)
        if not np.any(ok):
            return float("nan")
        return float(np.median(np.abs(z_meas[ok] - z_exp[ok])))

    if depth_used:
        residuals = [depth_residual(r, t) for (_rms, r, t) in scored]
        valid = [(d, s) for d, s in zip(residuals, scored) if np.isfinite(d)]
        if valid:
            # 有深度时按**深度残差**择优：重投影对沿光轴的整体缩放几乎不敏感，
            # 纯色方块在点数少时经常出现"重投影 0.3 px、深度差 200 mm"的假解。
            valid.sort(key=lambda p: p[0])
            best_res, best_sol = valid[0]
            if len(valid) > 1:
                second_res, second_sol = valid[1]
                rms_close = abs(second_sol[0] - best_sol[0]) < cfg.ambiguity_margin_px
                depth_close = abs(second_res - best_res) < cfg.depth_separation_mm
                if rms_close and depth_close:
                    # 重投影和深度都分不开 -> 不猜，宁可 UNKNOWN
                    res.ambiguous = True
                    res.reasons.append("AMBIGUOUS_UNRESOLVED")
                    res.rms_px = best_sol[0]
                    res.depth_residual_mm = best_res
                    return res
                res.ambiguous = False    # 至少有一条证据能分开，就不算二义
            best_rms, best_r, best_t = best_sol
        else:
            best_rms, best_r, best_t = scored[0]
    else:
        best_rms, best_r, best_t = scored[0]
        if len(scored) > 1 and (scored[1][0] - scored[0][0]) < cfg.ambiguity_margin_px:
            res.ambiguous = True
            res.reasons.append("AMBIGUOUS_NO_DEPTH")
            res.rms_px = best_rms
            return res

    # ---- 精修 ----
    if cfg.refine:
        try:
            r2, t2 = best_r.copy(), best_t.copy()
            r2, t2 = cv2.solvePnPRefineLM(obj.reshape(-1, 1, 3), pts.reshape(-1, 1, 2),
                                          K, dist, r2.reshape(3, 1), t2.reshape(3, 1))
            r2 = r2.reshape(3)
            t2 = t2.reshape(3)
            rms2 = _reprojection_rms(obj, pts, r2, t2, K, dist)
            if rms2 <= best_rms:
                best_r, best_t, best_rms = r2, t2, rms2
        except cv2.error:
            pass

    R = cv2.Rodrigues(best_r)[0]
    res.rms_px = best_rms
    _fill_pose(res, R, best_t, cfg)
    if depth_used:
        res.depth_residual_mm = depth_residual(best_r, best_t)

    # ---- 深度交叉校验：PnP 平移 vs 深度抬升 + Kabsch ----
    if depth_used:
        z = sample_depth_mm(depth_mm, pts)
        ok = np.isfinite(z)
        if int(ok.sum()) >= 3:
            Q = lift_to_camera(pts[ok], K, z[ok])
            Rk, tk = kabsch(obj[ok], Q)
            res.pnp_vs_depth_delta_mm = float(np.linalg.norm(tk - best_t) * 1000.0)

    # ---- 定级 ----
    reasons = res.reasons
    degraded = False
    if not np.isfinite(res.depth_residual_mm):
        pass
    elif res.depth_residual_mm > cfg.max_depth_residual_mm:
        reasons.append("DEPTH_RESIDUAL_TOO_LARGE")
        degraded = True
    if np.isfinite(res.pnp_vs_depth_delta_mm) and res.pnp_vs_depth_delta_mm > cfg.crosscheck_mm:
        reasons.append("PNP_VS_DEPTH_DISAGREE")
        degraded = True
    if res.tilt_deg > 25.0:
        reasons.append("TILTED")

    if degraded:
        res.status = UNKNOWN
    elif n >= 6 and not res.ambiguous:
        res.status = FULL
    else:
        res.status = PARTIAL
    return res


def _fill_pose(res: PoseResult, R: np.ndarray, t: np.ndarray, cfg: PoseConfig) -> None:
    res.t_cam_m = [float(v) for v in t]
    res.q_xyzw = _quat_xyzw(R)
    yaw, tilt, equiv = _yaw_and_tilt(R, cfg.up_cam)
    res.yaw_deg = yaw
    res.tilt_deg = tilt
    res.yaw_equivalent_deg = equiv


# --------------------------------------------------------------------------- #
# 便捷入口：给 350 方块 / 200 塔顶
# --------------------------------------------------------------------------- #
def solve_block350(uv, visibility, K, dist, depth_mm=None, cfg=None) -> PoseResult:
    return solve_pose(uv, visibility, K, dist, BLOCK350_EDGE_M, depth_mm, cfg)


def solve_top200(uv, visibility, K, dist, depth_mm=None, cfg=None) -> PoseResult:
    return solve_pose(uv, visibility, K, dist, TOP200_EDGE_M, depth_mm, cfg)


def nearest_equivalent_yaw(yaw_equiv: Sequence[float], reference_deg: float) -> float:
    """在等价集里取离参考朝向最近的那个解。

    下游做对齐时必须用它——直接用 yaw_deg 会让机器人朝"数学正确但物理上多转了
    270°"的方向去转。
    """
    if not yaw_equiv:
        return float("nan")
    best = None
    for y in yaw_equiv:
        d = abs((y - reference_deg + 180.0) % 360.0 - 180.0)
        if best is None or d < best[0]:
            best = (d, y)
    return float(best[1])
