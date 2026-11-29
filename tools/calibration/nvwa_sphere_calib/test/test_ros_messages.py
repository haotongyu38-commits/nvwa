"""ROS 消息解析测试：证明深度图 / 点云这两条真实数据入口能正确工作。

需要 ROS 2 环境（`source /opt/ros/humble/setup.bash`）；没 source 时自动跳过，
不会让纯算法测试失败。

为什么不只是 mock
------------------
解析错一行（字节序、itemsize、深度 scale、ROI 偏移、内参 cx/cy 用反）都会
让球心偏移几厘米，而**拟合残差看起来依然很小**——这是本方案最危险的失效模式。
所以这里用"已知球心 → 合成本征图像 → 反解球心 → 比对真值"的闭环来钉死它。
"""

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy", reason="需要 source /opt/ros/humble/setup.bash")
sensor_msgs = pytest.importorskip("sensor_msgs")

from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField  # noqa: E402

from nvwa_sphere_calib.observer_node import (  # noqa: E402
    depth_image_to_xyz,
    pointcloud2_to_xyz,
)
from nvwa_sphere_calib.sphere_fit import ransac_sphere  # noqa: E402

R = 0.105


def make_cloud(points):
    """把 (N,3) 点打包成 PointCloud2（x/y/z 三个 float32 字段）。"""
    pts = np.asarray(points, dtype="<f4")
    msg = PointCloud2()
    msg.height = 1
    msg.width = pts.shape[0]
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * pts.shape[0]
    msg.is_dense = True
    msg.data = pts.tobytes()
    return msg


def make_depth_of_sphere(center, radius, k, width, height, encoding="32FC1", noise=0.0, seed=0):
    """合成一张"看着一个球"的深度图。返回 (Image, 球在画面里的像素框)。"""
    fx, fy, cx, cy = float(k[0]), float(k[4]), float(k[2]), float(k[5])
    c = np.asarray(center, dtype=float)
    rng = np.random.default_rng(seed)

    us, vs = np.meshgrid(np.arange(width), np.arange(height))
    dx = (us - cx) / fx
    dy = (vs - cy) / fy
    d = np.stack([dx, dy, np.ones_like(dx)], axis=-1)          # 射线方向，z 分量为 1

    # 射线 d=(dx,dy,1) 的模长是 1+dx²+dy²，**不是 1**；解 |t·d − c|² = R² 时
    # 二次项系数 a=|d|²，漏掉它会让球心整体偏掉。
    a = np.sum(d * d, axis=-1)
    b = np.sum(d * c, axis=-1)                                  # c·d
    disc = b * b - a * (np.dot(c, c) - radius * radius)
    hit = (disc > 0) & (b > 0)
    t = np.where(hit, (b - np.sqrt(np.maximum(disc, 0.0))) / a, 0.0)  # 近交点；z = t

    if noise > 0:
        t = t + rng.normal(scale=noise, size=t.shape) * hit

    if encoding == "16UC1":
        img = np.where(hit, np.clip(t * 1000.0, 0, 65535), 0).astype("<u2")
    else:
        img = np.where(hit, t, 0.0).astype("<f4")

    msg = Image()
    msg.height = height
    msg.width = width
    msg.encoding = encoding
    msg.is_bigendian = False
    msg.step = img.strides[0]
    msg.data = img.tobytes()

    col = hit.any(axis=0)
    row = hit.any(axis=1)
    if not col.any():
        raise AssertionError("球没有落进画面，测试场景写错了")
    u0, u1 = np.flatnonzero(col)[[0, -1]]
    v0, v1 = np.flatnonzero(row)[[0, -1]]
    return msg, (int(u0), int(v0), int(u1) + 1, int(v1) + 1)


K = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]   # fx,fy,cx,cy / 640x480


def test_pointcloud_roundtrip_exact():
    pts = np.array([[1.0, 2.0, 3.0], [-0.5, 0.25, 1.75], [0.0, 0.0, 4.0]])
    out = pointcloud2_to_xyz(make_cloud(pts))
    assert out.shape == (3, 3)
    assert np.allclose(out, pts, atol=1e-6)


def test_pointcloud_filters_invalid_and_range():
    pts = np.array([[1.0, 0.0, 0.0], [np.nan, 0.0, 1.0], [0.0, 0.0, 0.0], [50.0, 0.0, 0.0]])
    out = pointcloud2_to_xyz(make_cloud(pts), max_range_m=10.0)
    assert out.shape == (1, 3), f"应只留下 1 个有效点在量程内，实际 {out}"
    assert np.allclose(out[0], [1.0, 0.0, 0.0])


def test_pointcloud_missing_fields_raises():
    msg = make_cloud(np.zeros((2, 3)))
    msg.fields = [f for f in msg.fields if f.name != "z"]
    with pytest.raises(ValueError, match="x/y/z"):
        pointcloud2_to_xyz(msg)


def test_depth_float_encoding_recovers_sphere_center():
    center = np.array([0.12, -0.08, 1.85])
    msg, _ = make_depth_of_sphere(center, R, K, 640, 480, "32FC1")
    pts = depth_image_to_xyz(msg, K)
    assert pts.shape[0] > 1000
    res = ransac_sphere(pts, R, tol=0.012, min_inliers=500, seed=0)
    assert res.ok, res.reason
    err = np.linalg.norm(np.asarray(res.center) - center)
    assert err < 0.01, f"球心误差 {err*1000:.1f} mm"


def test_depth_uint16_scale_is_applied():
    """16UC1 单位是毫米；漏乘 0.001 会让球心偏到 1.85 m 之外。"""
    center = np.array([0.0, 0.0, 1.85])
    msg, _ = make_depth_of_sphere(center, R, K, 640, 480, "16UC1")
    pts = depth_image_to_xyz(msg, K, depth_scale=0.001)
    res = ransac_sphere(pts, R, tol=0.012, min_inliers=500, seed=0)
    assert res.ok, res.reason
    assert np.linalg.norm(np.asarray(res.center) - center) < 0.01


def test_depth_roi_keeps_geometry_correct():
    """ROI 必须保持像素坐标偏移；把 ROI 的 row 当 0 用会让球心偏掉。"""
    center = np.array([0.15, 0.10, 1.60])
    msg, box = make_depth_of_sphere(center, R, K, 640, 480, "32FC1")
    pts_roi = depth_image_to_xyz(msg, K, roi=box)
    res = ransac_sphere(pts_roi, R, tol=0.012, min_inliers=200, seed=0)
    assert res.ok, res.reason
    err = np.linalg.norm(np.asarray(res.center) - center)
    assert err < 0.01, f"带 ROI 时球心误差 {err*1000:.1f} mm"


def test_depth_noisy_still_within_tolerance():
    center = np.array([-0.10, 0.05, 2.10])
    msg, _ = make_depth_of_sphere(center, R, K, 640, 480, "32FC1", noise=0.004, seed=5)
    pts = depth_image_to_xyz(msg, K)
    res = ransac_sphere(pts, R, tol=0.015, min_inliers=400, seed=0)
    assert res.ok, res.reason
    assert np.linalg.norm(np.asarray(res.center) - center) < 0.02


def test_depth_empty_image_returns_nothing():
    msg = Image()
    msg.height, msg.width = 4, 4
    msg.encoding = "32FC1"
    msg.step = 4 * 4
    msg.data = np.zeros((4, 4), dtype="<f4").tobytes()
    assert depth_image_to_xyz(msg, K).shape == (0, 3)


def test_depth_unsupported_encoding_raises():
    msg = Image()
    msg.height, msg.width = 4, 4
    msg.encoding = "mono8"
    msg.step = 4
    msg.data = np.zeros((4, 4), dtype="u1").tobytes()
    with pytest.raises(ValueError, match="不支持"):
        depth_image_to_xyz(msg, K)


def test_camera_info_intrinsics_are_used_not_guessed():
    """换一组内参，反解出同一真值的球心必须也跟着正确——证明用的是传来的 K。"""
    k2 = [420.0, 0.0, 300.0, 0.0, 420.0, 250.0, 0.0, 0.0, 1.0]
    center = np.array([0.10, -0.05, 1.70])
    msg, _ = make_depth_of_sphere(center, R, k2, 640, 480, "32FC1")
    pts = depth_image_to_xyz(msg, k2)
    res = ransac_sphere(pts, R, tol=0.012, min_inliers=400, seed=0)
    assert res.ok, res.reason
    assert np.linalg.norm(np.asarray(res.center) - center) < 0.01
