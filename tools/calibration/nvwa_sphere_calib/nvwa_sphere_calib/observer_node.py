#!/usr/bin/env python3
"""球靶联合标定：观测节点。

干什么
------
同时订阅若干台传感器（深度相机 / 激光雷达），在每台里用**已知半径的球**拟合出
球心，把「同一次摆放」在各传感器坐标系下的球心记成一组 3D-3D 对应点，落到 JSON。
求解交给 ``sphere_solve``。

为什么这么设计
--------------
1. 每台传感器只看自己那一帧，**不需要时间同步**：球在采集期间不动即可。
   这是它相对手眼标定的最大便宜——手眼标定必须严格时间同步。
2. 采集靠**人工触发**（服务调用或按键），不靠自动判定"稳定了"。自动判定在
   真实噪声下极难调稳，而误采一组点会污染整个标定结果。
3. 稀疏的 MID360 单帧点太少，所以默认**累积多帧**再拟合（``accumulate``）。

刻意不做的事
------------
* 不猜半径、不猜外参初值。
* 检测失败就报失败（``ok:false`` + 原因），不写一个凑出来的球心。
"""

from __future__ import annotations

import json
import os
import sys
import time

import numpy as np

try:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import Image, CameraInfo, PointCloud2
    from std_srvs.srv import Trigger
    from visualization_msgs.msg import Marker, MarkerArray
except ImportError as exc:  # pragma: no cover - 只在没 source ROS 时触发
    sys.stderr.write(
        "需要 ROS 2 环境：先 `source /opt/ros/humble/setup.bash` 再运行。\n"
        f"原始错误: {exc}\n"
    )
    raise

from nvwa_sphere_calib.sphere_fit import ransac_sphere

DEFAULT_RADIUS_M = 0.105          # 五色石 210 mm
MARKER_NS = "sphere_calib"


# --------------------------------------------------------------------------- #
# 点云 / 深度图 → (N,3) 点
# --------------------------------------------------------------------------- #

def pointcloud2_to_xyz(msg, max_range_m=None):
    """把 PointCloud2 解析成 (N,3) float。手工解析，不依赖 sensor_msgs_py。

    只取 x/y/z 三个字段（Livox MID360 的 PointCloud2 一定有）。非有限值和
    距离为 0 的点（无回波）会被剔除。
    """
    names = {f.name: f for f in msg.fields}
    if not all(k in names for k in ("x", "y", "z")):
        raise ValueError(f"点云缺少 x/y/z 字段，实际字段: {list(names)}")
    if msg.point_step <= 0 or msg.width * msg.height <= 0:
        raise ValueError("点云为空")

    dtype = np.dtype({
        "names": ["x", "y", "z"],
        "formats": ["<f4", "<f4", "<f4"],
        "offsets": [names["x"].offset, names["y"].offset, names["z"].offset],
        "itemsize": msg.point_step,
    })
    count = msg.width * msg.height
    buf = bytes(msg.data)
    need = msg.point_step * count
    if len(buf) < need:
        raise ValueError(f"点云数据长度不足: {len(buf)} < {need}")
    arr = np.frombuffer(buf[:need], dtype=dtype, count=count)
    pts = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float64)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if pts.size == 0:
        return np.zeros((0, 3))
    if max_range_m is not None and max_range_m > 0:
        r = np.linalg.norm(pts, axis=1)
        pts = pts[(r > 1e-3) & (r <= max_range_m)]
    return pts


def depth_image_to_xyz(msg, k, depth_scale=None, roi=None):
    """深度图 + 内参 → (N,3)。支持 16UC1（整数）与 32FC1（浮点米）。

    ``depth_scale``: 16UC1 时乘的系数，默认 0.001（RealSense/Azure 常见）。
    ``roi``: (umin, vmin, umax, vmax) 像素框，用来只看球附近，避免把地板
        也纳入拟合。若不给则用全图（配合 RANSAC 也能工作，但更慢）。
    """
    h, w = msg.height, msg.width
    enc = msg.encoding
    if enc == "16UC1":
        arr = np.frombuffer(bytes(msg.data), dtype="<u2", count=h * w).reshape(h, w)
        z = arr.astype(np.float32)
        scale = 0.001 if depth_scale is None else float(depth_scale)
        z *= scale
    elif enc == "32FC1":
        arr = np.frombuffer(bytes(msg.data), dtype="<f4", count=h * w).reshape(h, w)
        z = arr.astype(np.float32)
        if depth_scale is not None:
            z *= float(depth_scale)
    else:
        raise ValueError(f"不支持的深度编码 {enc!r}（支持 16UC1 / 32FC1）")

    fx = float(k[0])
    fy = float(k[4])
    cx = float(k[2])
    cy = float(k[5])
    if fx <= 0 or fy <= 0:
        raise ValueError(f"内参非法: fx={fx}, fy={fy}")

    if roi:
        umin, vmin, umax, vmax = [int(v) for v in roi]
        umin, vmin = max(0, umin), max(0, vmin)
        umax, vmax = min(w, umax), min(h, vmax)
        if umax <= umin or vmax <= vmin:
            raise ValueError(f"ROI 非法: {roi}")
        z = z[vmin:vmax, umin:umax]
        vs, us = np.mgrid[vmin:vmax, umin:umax]
    else:
        vs, us = np.mgrid[0:h, 0:w]

    valid = np.isfinite(z) & (z > 0)
    if not np.any(valid):
        return np.zeros((0, 3))
    zz = z[valid]
    uu = us[valid].astype(np.float64)
    vv = vs[valid].astype(np.float64)
    x = (uu - cx) * zz / fx
    y = (vv - cy) * zz / fy
    return np.column_stack([x, y, zz.astype(np.float64)])


# --------------------------------------------------------------------------- #
# 节点
# --------------------------------------------------------------------------- #

class SensorStore:
    """一台传感器的最新数据与累积缓冲。"""

    def __init__(self, spec):
        self.spec = spec
        self.name = spec["name"]
        self.kind = spec["kind"]
        self.frame = spec.get("frame") or ""
        self.latest_xyz = None
        self.latest_stamp = None
        self.latest_wall = None
        self.k = None
        self.info_size = None
        self.cloud_buffer = []
        self.accumulate = int(spec.get("accumulate", 1))
        self.depth_scale = spec.get("depth_scale")
        self.roi = spec.get("roi")
        self.max_range_m = spec.get("max_range_m")
        self.tol_m = float(spec.get("tol_m", 0.015))
        self.min_inliers = int(spec.get("min_inliers", 40))
        self.min_inlier_ratio = float(spec.get("min_inlier_ratio", 0.20))

    def stash_cloud(self, pts):
        """稀疏雷达用：累积多帧再拟合。"""
        if self.accumulate <= 1:
            return pts
        self.cloud_buffer.append(pts)
        if len(self.cloud_buffer) > self.accumulate:
            self.cloud_buffer.pop(0)
        if not self.cloud_buffer:
            return pts
        return np.vstack(self.cloud_buffer)


class SphereObserver(Node):
    def __init__(self):
        super().__init__("sphere_calib_observer")
        self.declare_parameter("config_file", "")
        self.declare_parameter("sphere_radius_m", DEFAULT_RADIUS_M)
        self.declare_parameter("output_json", "sphere_calib_observations.json")
        self.declare_parameter("max_message_age_s", 2.0)
        self.declare_parameter("min_placements", 6)
        self.declare_parameter("auto_capture", False)
        self.declare_parameter("auto_min_placements_between", 1.0)

        self.radius = float(self.get_parameter("sphere_radius_m").value)
        self.output_json = str(self.get_parameter("output_json").value)
        self.max_age = float(self.get_parameter("max_message_age_s").value)
        self.min_placements = int(self.get_parameter("min_placements").value)
        self.auto_capture = bool(self.get_parameter("auto_capture").value)
        self.auto_gap = float(self.get_parameter("auto_min_placements_between").value)

        cfg_path = str(self.get_parameter("config_file").value)
        if not cfg_path:
            self.get_logger().fatal("必须给 config_file（见 config/sphere_calib.yaml）")
            raise SystemExit(2)
        import yaml
        with open(cfg_path, "r", encoding="utf-8") as fh:
            cfg = yaml.safe_load(fh) or {}
        specs = [s for s in (cfg.get("sensors") or []) if s.get("enabled", True)]
        if len(specs) < 2:
            self.get_logger().fatal(f"至少需要 2 台传感器，实际 {len(specs)}")
            raise SystemExit(2)

        self.sensors = {s["name"]: SensorStore(s) for s in specs}
        self.placements = []
        self._last_auto = 0.0

        qos = QoSProfile(depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)

        for st in self.sensors.values():
            s = st.spec
            if st.kind == "lidar":
                self.create_subscription(
                    PointCloud2, s["topic"],
                    lambda m, n=st.name: self._on_cloud(n, m), qos)
            elif st.kind == "depth":
                self.create_subscription(
                    Image, s["topic"],
                    lambda m, n=st.name: self._on_depth(n, m), qos)
                info_topic = s.get("camera_info_topic")
                if not info_topic:
                    raise SystemExit(f"深度相机 {st.name} 缺少 camera_info_topic")
                self.create_subscription(
                    CameraInfo, info_topic,
                    lambda m, n=st.name: self._on_info(n, m), qos)
            else:
                raise SystemExit(f"未知 kind={st.kind!r}（只支持 lidar / depth）")
            self.get_logger().info(
                f"传感器 {st.name}: kind={st.kind} topic={s['topic']} frame={st.frame or '(未知)'}")

        self.marker_pub = self.create_publisher(MarkerArray, "~/markers", 1)
        self.create_service(Trigger, "~/capture", self._on_capture)
        self.create_service(Trigger, "~/save", self._on_save)
        self.create_timer(1.0, self._on_tick)
        self.create_timer(0.5, self._publish_markers)

        self.get_logger().info(
            f"球半径 {self.radius:.4f} m；目标摆放次数 >= {self.min_placements}\n"
            f"  采集一次:  ros2 service call /sphere_calib_observer/capture std_srvs/srv/Trigger\n"
            f"  落盘:      ros2 service call /sphere_calib_observer/save std_srvs/srv/Trigger\n"
            f"  输出文件:  {os.path.abspath(self.output_json)}\n"
            f"  自动采集:  {'开' if self.auto_capture else '关（推荐，人工确认每次摆放）'}")

    # -- 回调 ------------------------------------------------------------- #

    def _on_info(self, name, msg):
        st = self.sensors[name]
        st.k = np.asarray(msg.k, dtype=float)
        st.info_size = (msg.width, msg.height)

    def _on_depth(self, name, msg):
        st = self.sensors[name]
        if st.k is None:
            return
        if st.info_size and (msg.width, msg.height) != tuple(st.info_size):
            self.get_logger().warn(
                f"{name}: 深度图 {msg.width}x{msg.height} 与 CameraInfo "
                f"{st.info_size} 尺寸不一致，可能深度的内参不是这张图的",
                throttle_duration_sec=5.0)
        try:
            pts = depth_image_to_xyz(msg, st.k, st.depth_scale, st.roi)
        except ValueError as exc:
            self.get_logger().warn(f"{name}: {exc}", throttle_duration_sec=5.0)
            return
        st.latest_xyz = pts
        st.latest_stamp = msg.header.stamp
        st.latest_wall = time.monotonic()
        if not st.frame:
            st.frame = msg.header.frame_id

    def _on_cloud(self, name, msg):
        st = self.sensors[name]
        try:
            pts = pointcloud2_to_xyz(msg, st.max_range_m)
        except ValueError as exc:
            self.get_logger().warn(f"{name}: {exc}", throttle_duration_sec=5.0)
            return
        st.latest_xyz = st.stash_cloud(pts)
        st.latest_stamp = msg.header.stamp
        st.latest_wall = time.monotonic()
        if not st.frame:
            st.frame = msg.header.frame_id

    # -- 采集 ------------------------------------------------------------- #

    def _detect_all(self):
        """对每台传感器做球拟合，返回 {name: result_dict}，不写盘。"""
        out = {}
        for st in self.sensors.values():
            if st.latest_xyz is None:
                out[st.name] = {"ok": False, "reason": "还没有收到数据"}
                continue
            age = time.monotonic() - (st.latest_wall or 0.0)
            if age > self.max_age:
                out[st.name] = {"ok": False, "reason": f"数据过期 {age:.1f}s"}
                continue
            res = ransac_sphere(
                st.latest_xyz, self.radius,
                tol=st.tol_m,
                min_inliers=st.min_inliers,
                min_inlier_ratio=st.min_inlier_ratio,
                seed=0,
            )
            d = res.as_dict()
            d["frame"] = st.frame
            d["points"] = int(st.latest_xyz.shape[0])
            out[st.name] = d
        return out

    def _try_record(self, trigger):
        det = self._detect_all()
        bad = {k: v.get("reason", "失败") for k, v in det.items() if not v["ok"]}
        if bad:
            detail = "; ".join(f"{k}: {r}" for k, r in bad.items())
            self.get_logger().warn(f"[{trigger}] 未采信，以下传感器没检出球 → {detail}")
            return False, f"未采信: {detail}"

        centers = {k: v["center"] for k, v in det.items()}
        placement = {
            "index": len(self.placements) + 1,
            "trigger": trigger,
            "stamp_wall": time.time(),
            "radius_m": self.radius,
            "centers": centers,
            "detection": det,
        }
        self.placements.append(placement)
        spread = self._spread(centers)
        self.get_logger().info(
            f"[{trigger}] 采信第 {len(self.placements)} 组摆放"
            + (f"，传感器间距 {spread:.3f} m" if spread is not None else ""))
        for k, v in det.items():
            rm = v.get("rmse_m", float("nan"))
            sig = v.get("center_sigma_m")
            sigtxt = (f"σ=({sig[0]*1000:.1f},{sig[1]*1000:.1f},{sig[2]*1000:.1f})mm"
                      if sig else "σ=未知")
            self.get_logger().info(
                f"    {k}: inliers={v['inlier_count']} ratio={v['inlier_ratio']:.2f} "
                f"rmse={rm*1000:.1f}mm {sigtxt}")
        return True, f"已记录第 {len(self.placements)} 组"

    @staticmethod
    def _spread(centers):
        arr = np.array(list(centers.values()), dtype=float)
        if arr.shape[0] < 2:
            return None
        return float(np.max(np.linalg.norm(arr - arr[0], axis=1)))

    def _on_capture(self, request, response):
        ok, msg = self._try_record("manual")
        response.success = bool(ok)
        response.message = msg
        return response

    def _on_save(self, request, response):
        ok, msg = self._save()
        response.success = bool(ok)
        response.message = msg
        return response

    def _save(self):
        if len(self.placements) < 2:
            return False, f"只有 {len(self.placements)} 组，至少 2 组才能求变换"
        names = list(self.sensors.keys())
        payload = {
            "schema": "nvwa_sphere_calib/1",
            "sphere_radius_m": self.radius,
            "sensor_names": names,
            "frames": {n: self.sensors[n].frame for n in names},
            "placement_count": len(self.placements),
            "placements": self.placements,
            "note": "centers 是同一物理球心在各传感器自身坐标系下的坐标；未做任何坐标变换。",
        }
        path = os.path.abspath(self.output_json)
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(payload, fh, ensure_ascii=False, indent=2)
        self.get_logger().info(f"已写入 {path}（{len(self.placements)} 组）")
        if len(self.placements) < self.min_placements:
            self.get_logger().warn(
                f"只有 {len(self.placements)} 组，低于建议的 {self.min_placements} 组；"
                f"解出来的外参统计置信度不足")
        return True, f"已写入 {path}"

    def _on_tick(self):
        if not self.auto_capture:
            return
        now = time.monotonic()
        if now - self._last_auto < self.auto_gap:
            return
        ok, _ = self._try_record("auto")
        if ok:
            self._last_auto = now

    # -- 可视化 ----------------------------------------------------------- #

    def _publish_markers(self):
        arr = MarkerArray()
        mid = 0
        for st in self.sensors.values():
            if st.latest_xyz is None or not st.frame:
                continue
            res = ransac_sphere(st.latest_xyz, self.radius, tol=st.tol_m,
                                min_inliers=st.min_inliers,
                                min_inlier_ratio=st.min_inlier_ratio, seed=0)
            if not res.ok:
                continue
            m = Marker()
            m.header.frame_id = st.frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = MARKER_NS
            m.id = mid
            mid += 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(res.center[0])
            m.pose.position.y = float(res.center[1])
            m.pose.position.z = float(res.center[2])
            m.pose.orientation.w = 1.0
            d = 2.0 * self.radius
            m.scale.x = m.scale.y = m.scale.z = d
            m.color.a = 0.35
            m.color.r = 1.0
            m.color.g = 0.8
            m.color.b = 0.1
            arr.markers.append(m)
        if arr.markers:
            self.marker_pub.publish(arr)


def main(argv=None):
    rclpy.init(args=argv)
    node = None
    try:
        node = SphereObserver()
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except ExternalShutdownException:
        # Ctrl-C / SIGTERM 时的正常退出路径；rclpy 会以异常形式抛出，不是错误
        pass
    finally:
        if node is not None:
            if node.placements:
                node._save()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
