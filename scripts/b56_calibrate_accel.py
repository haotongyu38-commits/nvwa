#!/usr/bin/env python3
"""Calibrate one RealSense accelerometer from stationary poses, not tower geometry.
Run against an IMU-only camera node. Reuse only on the same physical camera.
No driver, firmware, or system settings are modified.
"""
import argparse
import pathlib
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

G = 9.81


def fit_six(means):
    plus = np.array([means[(k, 1)] for k in range(3)])
    minus = np.array([means[(k, -1)] for k in range(3)])
    bias = (np.diag(plus) + np.diag(minus)) / 2
    span = np.diag(plus) - np.diag(minus)
    if np.any(span <= 0):
        raise ValueError("invalid opposite faces")
    scale = 2 * G / span
    if np.any(np.abs(bias) > 2) or np.any(scale < .75) or np.any(scale > 1.30):
        raise ValueError("bias/scale out of supported range")
    for (k, sign), raw in means.items():
        a = (raw - bias) * scale
        if abs(np.linalg.norm(a) - G) > .30 or sign * a[k] / np.linalg.norm(a) < .97:
            raise ValueError("six faces inconsistent: align each face more accurately")
    return bias, scale


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--topic", default="/br/wrist/imu")
    p.add_argument("--output", default="~/.config/nvwa/b56_d455_accel.txt")
    args = p.parse_args()
    output = pathlib.Path(args.output).expanduser().resolve()
    if output.exists():
        raise SystemExit(f"Refusing to overwrite {output}; choose a new --output or back up the old file.")
    rclpy.init()
    node = rclpy.create_node("b56_accel_calibration")
    samples = []
    def callback(m):
        if m.linear_acceleration_covariance[0] == -1 or m.angular_velocity_covariance[0] == -1:
            return
        a, w = m.linear_acceleration, m.angular_velocity
        samples.append((m.header.frame_id, m.header.stamp.sec * 10**9 + m.header.stamp.nanosec,
                        [a.x, a.y, a.z], [w.x, w.y, w.z]))
    sub = node.create_subscription(Imu, args.topic, callback, qos_profile_sensor_data)

    frame = None
    def capture():
        nonlocal frame
        end = time.monotonic() + .7
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
        samples.clear()
        end = time.monotonic() + 2.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
        if len(samples) < 150:
            raise ValueError(f"only {len(samples)} IMU samples")
        names = {s[0] for s in samples}
        stamps = np.array([s[1] for s in samples], dtype=np.int64)
        if len(names) != 1 or not next(iter(names)) or np.any(np.diff(stamps) <= 0) or stamps[-1] - stamps[0] < 1.5e9:
            raise ValueError("invalid frame or timestamps")
        current = next(iter(names))
        if frame is not None and current != frame:
            raise ValueError("IMU frame changed")
        a = np.array([s[2] for s in samples])
        w = np.array([s[3] for s in samples])
        if not np.isfinite(a).all() or not np.isfinite(w).all():
            raise ValueError("nonfinite sample")
        mean = a.mean(axis=0)
        if (np.quantile(np.linalg.norm(w, axis=1), .95) >= .15 or
                np.quantile(np.linalg.norm(a - mean, axis=1), .95) > .25):
            raise ValueError("camera not stationary; rest it on a stable support")
        if not 6.5 < np.linalg.norm(mean) < 13.:
            raise ValueError("implausible raw acceleration")
        frame = current
        print("mean:", np.round(mean, 4), "norm:", round(np.linalg.norm(mean), 4))
        return mean

    try:
        means = {}
        print("保持同一台 D455：正常水平、倒置水平、左端朝上、右端朝上、镜头朝上、镜头朝下。")
        print("六个正交方向各一次，使用稳定支撑；程序自动判断 IMU 轴正负。")
        while len(means) < 6:
            input(f"已采集 {len(means)}/6：摆稳新的正交方向后按回车（Ctrl+C 退出）")
            try:
                a = capture()
                k = int(np.argmax(np.abs(a)))
                sign = 1 if a[k] > 0 else -1
                if abs(a[k]) / np.linalg.norm(a) < .94:
                    raise ValueError("not an axis-aligned pose")
                if (k, sign) in means:
                    raise ValueError("this axis/sign was already sampled")
                means[(k, sign)] = a
                print("accepted:", "XYZ"[k], sign)
            except ValueError as e:
                print("重试:", e)
        bias, scale = fit_six(means)
        print("bias:", bias, "scale:", scale)
        checked = []
        while len(checked) < 2:
            input(f"独立验证 {len(checked)}/2：相机倾斜约45度且静止，换不同方向后按回车")
            try:
                a = (capture() - bias) * scale
                n = np.linalg.norm(a)
                if abs(n - G) > .30:
                    raise RuntimeError(f"independent norm validation failed: {n:.3f}; no calibration saved")
                u = a / n
                if np.max(np.abs(u)) > .92 or any(np.dot(u, old) > .90 for old in checked):
                    raise ValueError("choose a distinct non-axis-aligned orientation")
                checked.append(u)
                print("corrected norm:", round(n, 4))
            except ValueError as e:
                print("重试:", e)
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open("x") as f:
            f.write("B56_IMU_ACCEL_V1 " + frame + "\n")
            f.write(" ".join(f"{x:.10g}" for x in [*bias, *scale]) + "\n")
        print("已保存:", output)
        print("校准只适用于当前相机及当前驱动配置。仍需检查水平和已知倾角下的实际方向。")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
