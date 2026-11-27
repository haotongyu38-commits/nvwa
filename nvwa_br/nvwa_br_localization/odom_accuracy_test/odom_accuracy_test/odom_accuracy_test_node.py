#!/usr/bin/env python3
import argparse
import csv
import math
import os
import sys
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def signed_angle_error(measured_deg: float, target_deg: float) -> float:
    """方向感知的角度误差（nvwa 定制）。

    真值按绝对值填（转一圈就是 360）。但实际可能顺指针也可能逆时针转，
    直接 `measured - target` 在逆时针时会算出 -718° 这种垃圾数字。
    按实测转向决定目标符号再作差：

        实测 +358°（顺时针），目标 360 -> -2.0°（少转 2 度）
        实测 -358°（逆时针），目标 360 -> +2.0°（少转 2 度，方向相反）
    """
    if abs(target_deg) < 1e-9:
        return measured_deg
    if abs(measured_deg) < 1e-9:
        return -abs(target_deg)
    return measured_deg - math.copysign(abs(target_deg), measured_deg)


@dataclass
class Sample:
    stamp: float
    x: float
    y: float
    z: float
    yaw: float
    vx: float
    vy: float
    wz: float


class OdomAccuracyTester(Node):
    def __init__(
        self,
        topic: str,
        target_distance: Optional[float],
        target_angle_deg: Optional[float],
        print_hz: float,
        csv_path: Optional[str],
    ) -> None:
        super().__init__('odom_accuracy_test')
        self.topic = topic
        self.target_distance = target_distance
        self.target_angle_deg = target_angle_deg
        self.print_period = 1.0 / max(print_hz, 0.5)
        self.csv_path = csv_path

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.sub = self.create_subscription(Odometry, topic, self.odom_callback, qos)

        self.start: Optional[Sample] = None
        self.prev: Optional[Sample] = None
        self.latest: Optional[Sample] = None
        self.path_length = 0.0
        self.total_yaw = 0.0
        self.last_print = 0.0
        self.sample_count = 0
        self.csv_file = None
        self.csv_writer = None

        if csv_path:
            parent = os.path.dirname(os.path.abspath(csv_path))
            if parent:
                os.makedirs(parent, exist_ok=True)
            self.csv_file = open(csv_path, 'w', newline='', encoding='utf-8')
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                'time_s', 'x_m', 'y_m', 'z_m', 'yaw_deg',
                'forward_m', 'lateral_m', 'displacement_m', 'path_length_m',
                'yaw_change_deg', 'vx_mps', 'vy_mps', 'wz_degps',
            ])

        print('\n=== 实车里程计精度测试 ===')
        print(f'订阅话题: {topic}')
        if target_distance is not None:
            print(f'直线真值: {target_distance:.4f} m')
        if target_angle_deg is not None:
            print(f'旋转真值: {target_angle_deg:.2f} deg')
        if target_distance is None and target_angle_deg is None:
            print('未设置真值：仅实时显示位移/漂移，结束后不会计算百分比误差。')
        if csv_path:
            print(f'CSV记录: {csv_path}')
        print('第一个收到的里程计数据会自动作为起点。')
        print('测试完成后按 Ctrl+C，终端会输出最终结果。\n')

    def odom_callback(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        t = msg.twist.twist
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = self.get_clock().now().nanoseconds * 1e-9

        s = Sample(
            stamp=stamp,
            x=p.x,
            y=p.y,
            z=p.z,
            yaw=quat_to_yaw(q.x, q.y, q.z, q.w),
            vx=t.linear.x,
            vy=t.linear.y,
            wz=t.angular.z,
        )

        if self.start is None:
            self.start = s
            self.prev = s
            self.latest = s
            self.sample_count = 1
            self.last_print = time.monotonic()
            print(
                f'起点锁定: x={s.x:.4f} m, y={s.y:.4f} m, '
                f'yaw={math.degrees(s.yaw):.2f} deg\n'
            )
            return

        assert self.prev is not None
        self.path_length += math.hypot(s.x - self.prev.x, s.y - self.prev.y)
        self.total_yaw += wrap_to_pi(s.yaw - self.prev.yaw)
        self.prev = s
        self.latest = s
        self.sample_count += 1

        metrics = self.compute_metrics(s)
        if self.csv_writer is not None:
            self.csv_writer.writerow([
                f'{s.stamp - self.start.stamp:.6f}',
                f'{s.x:.6f}', f'{s.y:.6f}', f'{s.z:.6f}',
                f'{math.degrees(s.yaw):.6f}',
                f'{metrics["forward"]:.6f}',
                f'{metrics["lateral"]:.6f}',
                f'{metrics["displacement"]:.6f}',
                f'{self.path_length:.6f}',
                f'{math.degrees(self.total_yaw):.6f}',
                f'{s.vx:.6f}', f'{s.vy:.6f}', f'{math.degrees(s.wz):.6f}',
            ])

        now = time.monotonic()
        if now - self.last_print >= self.print_period:
            self.last_print = now
            self.print_live(metrics, s)

    def compute_metrics(self, s: Sample):
        assert self.start is not None
        dx = s.x - self.start.x
        dy = s.y - self.start.y
        c = math.cos(self.start.yaw)
        sn = math.sin(self.start.yaw)
        forward = c * dx + sn * dy
        lateral = -sn * dx + c * dy
        displacement = math.hypot(dx, dy)
        return {
            'dx': dx,
            'dy': dy,
            'forward': forward,
            'lateral': lateral,
            'displacement': displacement,
        }

    def print_live(self, m, s: Sample) -> None:
        parts = [
            f'前向 {m["forward"]:+.3f} m',
            f'横漂 {m["lateral"]:+.3f} m',
            f'位移 {m["displacement"]:.3f} m',
            f'路径 {self.path_length:.3f} m',
            f'转角 {math.degrees(self.total_yaw):+.2f} deg',
            f'速度 {math.hypot(s.vx, s.vy):.3f} m/s',
        ]
        if self.target_distance is not None and abs(self.target_distance) > 1e-9:
            err = m['forward'] - self.target_distance
            parts.append(f'距离误差 {err:+.3f} m ({err / self.target_distance * 100:+.2f}%)')
        if self.target_angle_deg is not None and abs(self.target_angle_deg) > 1e-9:
            yaw_deg = math.degrees(self.total_yaw)
            err = signed_angle_error(yaw_deg, self.target_angle_deg)
            parts.append(f'角度误差 {err:+.2f} deg '
                         f'({err / abs(self.target_angle_deg) * 100:+.2f}%)')
        print(' | '.join(parts))

    def print_summary(self) -> None:
        print('\n\n========== 测试结果 ==========', flush=True)
        if self.start is None or self.latest is None:
            print('没有收到里程计数据。请检查 topic 名称和 QoS。')
            return

        m = self.compute_metrics(self.latest)
        elapsed = max(self.latest.stamp - self.start.stamp, 0.0)
        yaw_deg = math.degrees(self.total_yaw)

        print(f'采样数          : {self.sample_count}')
        print(f'测试时长        : {elapsed:.3f} s')
        print(f'前向位移        : {m["forward"]:+.4f} m')
        print(f'横向漂移        : {m["lateral"]:+.4f} m')
        print(f'起终点直线距离  : {m["displacement"]:.4f} m')
        print(f'累计路径长度    : {self.path_length:.4f} m')
        print(f'累计航向变化    : {yaw_deg:+.3f} deg')

        if self.target_distance is not None:
            err = m['forward'] - self.target_distance
            print('\n--- 直线距离精度 ---')
            print(f'人工测量真值    : {self.target_distance:.4f} m')
            print(f'里程计测量值    : {m["forward"]:.4f} m')
            print(f'距离误差        : {err:+.4f} m')
            if abs(self.target_distance) > 1e-9:
                print(f'距离相对误差    : {err / self.target_distance * 100:+.3f} %')
            print(f'横向漂移        : {m["lateral"]:+.4f} m')

        if self.target_angle_deg is not None:
            # 方向感知：逆时针转一圈不能算成 -718°
            err = signed_angle_error(yaw_deg, self.target_angle_deg)
            direction = ('顺时针' if yaw_deg > 0.05
                         else '逆时针' if yaw_deg < -0.05 else '未转动')
            print('\n--- 航向角精度 ---')
            print(f'人工测量真值    : {abs(self.target_angle_deg):.3f} deg'
                  f'（{direction}）')
            print(f'里程计测量值    : {yaw_deg:.3f} deg')
            print(f'角度误差        : {err:+.3f} deg')
            if abs(self.target_angle_deg) > 1e-9:
                print(f'角度相对误差    : '
                      f'{err / abs(self.target_angle_deg) * 100:+.3f} %')

        if self.target_distance is None and self.target_angle_deg is None:
            print('\n提示：下次加 --distance 或 --angle 参数即可直接计算精度误差。')

        if self.csv_path:
            print(f'\nCSV已保存       : {self.csv_path}')
        print('==============================\n')

    def close(self) -> None:
        if self.csv_file is not None:
            self.csv_file.flush()
            self.csv_file.close()
            self.csv_file = None


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description='ROS 2 实车里程计精度测试：实时终端输出 + 可选 CSV。'
    )
    parser.add_argument(
        '--topic', default='/red_standard_robot1/odometry',
        help='nav_msgs/msg/Odometry 话题，默认 /red_standard_robot1/odometry',
    )
    parser.add_argument(
        '--distance', type=float, default=None,
        help='直线测试人工真值，单位 m，例如 2.0',
    )
    parser.add_argument(
        '--angle', type=float, default=None,
        help='旋转测试人工真值，单位 deg，例如 360 或 -90',
    )
    parser.add_argument(
        '--print-hz', type=float, default=5.0,
        help='终端刷新频率，默认 5 Hz',
    )
    parser.add_argument(
        '--csv', default=None,
        help='可选 CSV 输出路径，例如 ~/odom_2m.csv',
    )
    return parser.parse_known_args(argv)


def main(args=None):
    cli_args = sys.argv[1:] if args is None else args
    parsed, ros_args = parse_args(cli_args)
    if parsed.csv:
        parsed.csv = os.path.expanduser(parsed.csv)

    rclpy.init(args=ros_args)
    node = OdomAccuracyTester(
        topic=parsed.topic,
        target_distance=parsed.distance,
        target_angle_deg=parsed.angle,
        print_hz=parsed.print_hz,
        csv_path=parsed.csv,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.print_summary()
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
