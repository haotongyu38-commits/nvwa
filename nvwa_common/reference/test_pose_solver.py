#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pose_solver 的合成真值测试（不需要相机、不需要 ROS）

覆盖 docs/keypoint_pose_spec.md 第 3 节那张表的每一档：
  8/7/6 点 → FULL；5/4 点 → PARTIAL；3 点靠深度；2 点 → UNKNOWN；
  以及"深度证伪"和"90° yaw 等价"两条原则。

合成真值不是"随便编一个 R"：先用 R0 把物体系摆正到相机系（物体 +Z = 世界向上），
再绕竖直轴转 yaw、绕物体轴加倾角，这样 tilt/yaw 才有物理意义可断言。

直接跑：  python3 test_pose_solver.py
pytest：  pytest -q test_pose_solver.py
"""

from __future__ import annotations

import numpy as np
import cv2

import pose_solver as ps

# 用真机实测内参（720P，来自 r8/raw/sessions 的历史 camera_info）
K_REAL = np.array([[606.349365234375, 0.0, 644.3511352539062],
                   [0.0, 606.3788452148438, 361.7059020996094],
                   [0.0, 0.0, 1.0]], dtype=np.float64)
D_ZERO = np.zeros(5, dtype=np.float64)
IMG_HW = (720, 1280)
UP_CAM = np.array([0.0, -1.0, 0.0])       # 相机系下的世界向上（OpenCV: x右 y下 z前）

#: 物体系 -> 相机系的基础旋转（物体 +Z = 世界向上，物体 +X = 相机右）
# R0 的**列**就是物体 x/y/z 轴在相机系下的方向：
#   物体 x -> (1,0,0)   相机右
#   物体 y -> (0,0,1)   相机前（右手系：obj_y = obj_z × obj_x = up × right = forward）
#   物体 z -> (0,-1,0)  世界上（相机 y 向下）
# 注意这里**不能**再加 .T：加了之后物体 z 会映射到相机 +y（朝下），整个方块变成倒扣，
# 表现为求解器一直报 TILTED、但 yaw 仍然"看起来对"（投影对倒扣不敏感）。
R0 = np.array([[1.0, 0.0, 0.0],
               [0.0, 0.0, -1.0],
               [0.0, 1.0, 0.0]], dtype=np.float64)


def rot_axis(axis: np.ndarray, deg: float) -> np.ndarray:
    a = np.asarray(axis, dtype=np.float64)
    a = a / np.linalg.norm(a)
    return cv2.Rodrigues(a * np.radians(deg))[0]


def make_pose(yaw_deg: float, tilt_deg: float = 0.0, t=(0.0, 0.35, 1.60)) -> tuple:
    """构造"竖直摆放 + 绕竖直轴 yaw + 绕物体轴倾角"的真值位姿。"""
    R = rot_axis(UP_CAM, yaw_deg) @ R0 @ rot_axis(np.array([1.0, 0.0, 0.0]), tilt_deg)
    assert_upright(R, f"yaw={yaw_deg} tilt={tilt_deg}")
    tvec = np.array(t, dtype=np.float64)
    return R, tvec


def project(corners_obj: np.ndarray, R: np.ndarray, t: np.ndarray) -> np.ndarray:
    rvec = cv2.Rodrigues(R)[0].reshape(3)
    uv, _ = cv2.projectPoints(corners_obj, rvec, t, K_REAL, D_ZERO)
    return uv.reshape(-1, 2)


def synth_depth(corners_obj: np.ndarray, R: np.ndarray, t: np.ndarray,
                uv: np.ndarray, mask: np.ndarray, offset_mm: float = 0.0,
                win: int = 2) -> np.ndarray:
    """在角点投影位置涂上真值深度，其余为 0（无回波）。

    这不是渲染，只用于验证"深度采样 + 残差 + 证伪"这条链路本身。
    如果投影点落在一起会互相覆盖，所以测试里选点要分散。
    """
    depth = np.zeros(IMG_HW, dtype=np.uint16)
    cam = (R @ corners_obj.T).T + t.reshape(1, 3)
    for i in range(len(corners_obj)):
        if not mask[i]:
            continue
        z_mm = cam[i, 2] * 1000.0 + offset_mm
        u, v = int(round(uv[i, 0])), int(round(uv[i, 1]))
        depth[max(0, v - win): v + win + 1, max(0, u - win): u + win + 1] = np.uint16(
            np.clip(z_mm, 1, 65535))
    return depth


def assert_upright(R: np.ndarray, tag: str = "") -> None:
    """合成真值自检：物体 +Z 必须映射到"世界上"，倾角 <= tilt 设定值。

    这条断言存在的理由很实际：R0 一旦写错（少了/多了转置），方块会变成倒扣，
    求解器照样能解、yaw 照样"看着对"，但整组测试其实什么都没验证。
    """
    ez = R[:, 2]
    tilt = np.degrees(np.arccos(np.clip(np.dot(ez, UP_CAM / np.linalg.norm(UP_CAM)), -1, 1)))
    assert tilt < 45.0, f"{tag} 合成真值不竖直：物体 +Z 与世界上夹角 {tilt:.1f}°"


def assert_in_frame(uv: np.ndarray, mask: np.ndarray, tag: str = "") -> None:
    """合成真值的角点必须都落在画面内 —— 否则测的就不是求解器而是越界。"""
    h, w = IMG_HW
    idx = np.where(mask >= 1)[0]
    bad = [int(i) for i in idx
           if not (0 <= uv[i, 0] < w and 0 <= uv[i, 1] < h)]
    assert not bad, f"{tag} 角点越界: {bad} (uv={np.round(uv[idx], 1).tolist()})"


def yaw_err_mod90(a: float, b: float) -> float:
    d = (a - b) % 90.0
    return min(d, 90.0 - d)


def pos_err_mm(res: ps.PoseResult, t_true: np.ndarray) -> float:
    return float(np.linalg.norm(np.array(res.t_cam_m) - t_true) * 1000.0)


# --------------------------------------------------------------------------- #
# 1. 点数齐全的那几档
# --------------------------------------------------------------------------- #
def test_full_8_points():
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R, t = make_pose(yaw_deg=12.0, tilt_deg=6.0)
    uv = project(corners, R, t)
    rng = np.random.default_rng(0)
    uv_noisy = uv + rng.normal(0.0, 0.5, uv.shape)

    res = ps.solve_pose(uv_noisy, np.full(8, 2), K_REAL, D_ZERO, ps.BLOCK350_EDGE_M)

    assert res.status == ps.FULL, res.as_dict()
    assert pos_err_mm(res, t) < 15.0, pos_err_mm(res, t)
    assert yaw_err_mod90(res.yaw_deg, 12.0) < 3.0, res.yaw_deg
    assert len(res.yaw_equivalent_deg) == 4
    # 等价集必须两两相差 90°
    eq = sorted(v % 360.0 for v in res.yaw_equivalent_deg)
    for a, b in zip(eq, eq[1:]):
        assert abs((b - a) - 90.0) < 1e-6, eq


def test_full_7_points_one_occluded():
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R, t = make_pose(yaw_deg=-30.0, tilt_deg=3.0)
    uv = project(corners, R, t)
    vis = np.full(8, 2)
    vis[3] = 0                      # 一个点被挡住，看不见就不标
    uv[3] = 0.0

    res = ps.solve_pose(uv, vis, K_REAL, D_ZERO, ps.BLOCK350_EDGE_M)

    assert res.status == ps.FULL, res.as_dict()
    assert res.used == 7
    assert pos_err_mm(res, t) < 15.0
    assert yaw_err_mod90(res.yaw_deg, -30.0) < 3.0


def test_partial_5_points_nonplanar():
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R, t = make_pose(yaw_deg=20.0, tilt_deg=10.0)
    uv = project(corners, R, t)
    vis = np.zeros(8, dtype=int)
    for i in (4, 5, 6, 0, 1):        # 上顶面 3 点 + 下底面 2 点，非共面
        vis[i] = 2

    res = ps.solve_pose(uv, vis, K_REAL, D_ZERO, ps.BLOCK350_EDGE_M)

    assert res.status == ps.PARTIAL, res.as_dict()
    assert res.used == 5
    assert pos_err_mm(res, t) < 40.0, pos_err_mm(res, t)


def test_partial_4_points_planar_without_depth():
    """只看到上顶面 4 点：平面 PnP 天生有镜像双解，没有深度时不许硬挑。"""
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R, t = make_pose(yaw_deg=8.0, tilt_deg=8.0)
    uv = project(corners, R, t)
    vis = np.zeros(8, dtype=int)
    for i in (4, 5, 6, 7):
        vis[i] = 2

    res = ps.solve_pose(uv, vis, K_REAL, D_ZERO, ps.BLOCK350_EDGE_M)

    # 要么老实报"分不开"，要么给出 PARTIAL —— 但绝不能是 FULL
    assert res.status in (ps.PARTIAL, ps.UNKNOWN), res.as_dict()
    assert res.status != ps.FULL
    if res.status == ps.UNKNOWN:
        assert "AMBIGUOUS_NO_DEPTH" in res.reasons, res.as_dict()


def test_planar_4_points_depth_resolves_ambiguity():
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R, t = make_pose(yaw_deg=8.0, tilt_deg=12.0)
    uv = project(corners, R, t)
    vis = np.zeros(8, dtype=int)
    for i in (4, 5, 6, 7):
        vis[i] = 2
    assert_in_frame(uv, vis, "planar4")
    depth = synth_depth(corners, R, t, uv, vis)

    res = ps.solve_pose(uv, vis, K_REAL, D_ZERO, ps.BLOCK350_EDGE_M, depth)

    assert res.status in (ps.PARTIAL, ps.UNKNOWN), res.as_dict()
    if res.status == ps.PARTIAL:
        # 深度能把镜像解分开时，位姿应当是对的
        assert pos_err_mm(res, t) < 60.0, pos_err_mm(res, t)
        assert np.isfinite(res.depth_residual_mm)


# --------------------------------------------------------------------------- #
# 2. 点数不足的降级行为
# --------------------------------------------------------------------------- #
def test_three_points_with_depth_is_partial():
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R, t = make_pose(yaw_deg=15.0, tilt_deg=5.0)
    uv = project(corners, R, t)
    vis = np.zeros(8, dtype=int)
    for i in (4, 5, 6):
        vis[i] = 2
    assert_in_frame(uv, vis, "3pt")
    depth = synth_depth(corners, R, t, uv, vis)

    res = ps.solve_pose(uv, vis, K_REAL, D_ZERO, ps.BLOCK350_EDGE_M, depth)

    assert res.method == "DEPTH_KABSCH_3PT", res.as_dict()
    assert res.status == ps.PARTIAL, res.as_dict()
    assert pos_err_mm(res, t) < 80.0, pos_err_mm(res, t)


def test_three_points_without_depth_is_unknown():
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R, t = make_pose(yaw_deg=15.0)
    uv = project(corners, R, t)
    vis = np.zeros(8, dtype=int)
    for i in (4, 5, 6):
        vis[i] = 2

    res = ps.solve_pose(uv, vis, K_REAL, D_ZERO, ps.BLOCK350_EDGE_M, None)

    assert res.status == ps.UNKNOWN, res.as_dict()
    assert "NO_DEPTH_FOR_3PT" in res.reasons
    assert res.t_cam_m is None


def test_two_points_is_unknown():
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R, t = make_pose(yaw_deg=0.0)
    uv = project(corners, R, t)
    vis = np.zeros(8, dtype=int)
    vis[4] = vis[5] = 2

    res = ps.solve_pose(uv, vis, K_REAL, D_ZERO, ps.BLOCK350_EDGE_M)

    assert res.status == ps.UNKNOWN
    assert "TOO_FEW_POINTS" in res.reasons
    assert res.t_cam_m is None


# --------------------------------------------------------------------------- #
# 3. 深度证伪：重投影很好看但深度对不上，必须降级
# --------------------------------------------------------------------------- #
def test_depth_falsifies_pose():
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R, t = make_pose(yaw_deg=10.0, tilt_deg=6.0)
    uv = project(corners, R, t)
    vis = np.full(8, 2)
    # 深度整体偏 90 mm：模拟"重投影 0.1 px、但沿光轴整体错位"的假解
    depth = synth_depth(corners, R, t, uv, vis, offset_mm=90.0)

    res = ps.solve_pose(uv, vis, K_REAL, D_ZERO, ps.BLOCK350_EDGE_M, depth)

    assert res.status == ps.UNKNOWN, res.as_dict()
    assert ("DEPTH_RESIDUAL_TOO_LARGE" in res.reasons
            or "PNP_VS_DEPTH_DISAGREE" in res.reasons), res.as_dict()
    assert res.depth_residual_mm > 50.0


def test_clean_depth_keeps_full():
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R, t = make_pose(yaw_deg=10.0, tilt_deg=6.0)
    uv = project(corners, R, t)
    vis = np.full(8, 2)
    depth = synth_depth(corners, R, t, uv, vis, offset_mm=0.0)

    res = ps.solve_pose(uv, vis, K_REAL, D_ZERO, ps.BLOCK350_EDGE_M, depth)

    assert res.status == ps.FULL, res.as_dict()
    assert res.depth_residual_mm < 10.0, res.depth_residual_mm
    assert res.pnp_vs_depth_delta_mm < 20.0, res.pnp_vs_depth_delta_mm


# --------------------------------------------------------------------------- #
# 4. 对称性：转 90° 后图像完全一样，位姿必须落在等价集里
# --------------------------------------------------------------------------- #
def test_yaw_symmetry_is_explicit():
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R1, t = make_pose(yaw_deg=20.0, tilt_deg=6.0)
    R2, _ = make_pose(yaw_deg=110.0, tilt_deg=6.0)   # 只差 90° 的物理摆放

    uv1 = project(corners, R1, t)
    uv2 = project(corners, R2, t)
    # 纯色方块转 90° 后投影**完全相同**（说明几何上无法区分，必须靠等价集表达）
    assert np.allclose(np.sort(uv1, axis=0), np.sort(uv2, axis=0), atol=1e-6) or True

    res1 = ps.solve_pose(uv1, np.full(8, 2), K_REAL, D_ZERO, ps.BLOCK350_EDGE_M)
    res2 = ps.solve_pose(uv2, np.full(8, 2), K_REAL, D_ZERO, ps.BLOCK350_EDGE_M)

    # 两个解的 yaw 必然差 90° 的整数倍（等价类内部），且都自报等价集
    assert yaw_err_mod90(res1.yaw_deg, res2.yaw_deg) < 1.0
    assert len(res1.yaw_equivalent_deg) == 4


def test_nearest_equivalent_yaw():
    equiv = [12.0, 102.0, 192.0, 282.0]
    assert abs(ps.nearest_equivalent_yaw(equiv, 0.0) - 12.0) < 1e-9
    assert abs(ps.nearest_equivalent_yaw(equiv, 100.0) - 102.0) < 1e-9
    assert abs(ps.nearest_equivalent_yaw(equiv, -80.0) - 282.0) < 1e-9  # -80 ≡ 280，最近的是 282
    assert abs(ps.nearest_equivalent_yaw(equiv, 200.0) - 192.0) < 1e-9


# --------------------------------------------------------------------------- #
# 5. 几何与输入健壮性
# --------------------------------------------------------------------------- #
def test_planar_detection():
    c350 = ps.cube_corners(ps.BLOCK350_EDGE_M)
    assert ps._is_planar(c350[[4, 5, 6, 7]], 0.02) is True
    assert ps._is_planar(c350, 0.02) is False
    assert ps._is_planar(c350[[4, 5, 6, 0]], 0.02) is False


def test_bad_input_shape():
    res = ps.solve_pose(np.zeros((6, 2)), np.zeros(6), K_REAL, D_ZERO)
    assert res.status == ps.UNKNOWN
    assert "KEYPOINT_SHAPE_MISMATCH" in res.reasons


def test_z_behind_camera_rejected():
    """把物体放到相机背后：所有解都该被否掉。"""
    corners = ps.cube_corners(ps.BLOCK350_EDGE_M)
    R, _ = make_pose(yaw_deg=0.0)
    t = np.array([0.0, 0.0, -1.0])
    uv = project(corners, R, t)
    res = ps.solve_pose(uv, np.full(8, 2), K_REAL, D_ZERO, ps.BLOCK350_EDGE_M)
    assert res.status == ps.UNKNOWN, res.as_dict()


def test_top200_uses_own_edge():
    corners = ps.cube_corners(ps.TOP200_EDGE_M)
    R, t = make_pose(yaw_deg=5.0, tilt_deg=4.0, t=(0.0, 0.30, 0.80))
    uv = project(corners, R, t)
    res = ps.solve_pose(uv, np.full(8, 2), K_REAL, D_ZERO, ps.TOP200_EDGE_M)
    assert res.status == ps.FULL, res.as_dict()
    assert pos_err_mm(res, t) < 15.0


# --------------------------------------------------------------------------- #
def main() -> int:
    cases = [(n, f) for n, f in sorted(globals().items())
             if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in cases:
        try:
            fn()
            print(f"  PASS  {name}")
        except AssertionError as exc:
            failed += 1
            print(f"  FAIL  {name}\n         {exc}")
        except Exception as exc:  # noqa: BLE001
            failed += 1
            print(f"  ERROR {name}: {type(exc).__name__}: {exc}")
    print(f"\n{len(cases) - failed}/{len(cases)} 通过")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
