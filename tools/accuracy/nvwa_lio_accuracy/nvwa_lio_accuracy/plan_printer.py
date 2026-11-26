#!/usr/bin/env python3
"""把 Nav2 规划出来的路径翻译成"往哪走、走多远、转多少"，打印到终端。

为什么不直接看 RViz
--------------------
RViz 能看见线，但看不见"第一段往左横移 0.4 m、然后右转 12°"这种可执行数字。
在还没有接底盘的情况下，这张表就是唯一能人手核对规划结果的东西。

只订阅 `nav_msgs/Path`，不发布任何东西。
"""

from __future__ import annotations

import math

import rclpy
from nav_msgs.msg import Path
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from nvwa_lio_accuracy.plan_math import analyze_path, thin_indices
from nvwa_lio_accuracy.track_math import yaw_from_quaternion


class PlanPrinter(Node):
    def __init__(self) -> None:
        super().__init__("plan_printer")

        self.declare_parameter("plan_topic", "/plan")
        self.declare_parameter("max_rows", 40)
        self.declare_parameter("min_interval_s", 2.0)
        self.declare_parameter("print_segments", True)

        topic = str(self.get_parameter("plan_topic").value)
        self.max_rows = int(self.get_parameter("max_rows").value)
        self.min_interval_s = float(self.get_parameter("min_interval_s").value)
        self.print_segments = bool(
            self.get_parameter("print_segments").value)

        self._last_print_s: float | None = None
        self._last_signature: tuple | None = None

        self.create_subscription(Path, topic, self._on_plan, 10)
        self.get_logger().info(
            f"监听 {topic}，等待规划结果…（Nav2 起来并下发目标后才会打印）")

    def _on_plan(self, msg: Path) -> None:
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if (self._last_print_s is not None
                and now_s - self._last_print_s < self.min_interval_s):
            return

        points = []
        for stamped in msg.poses:
            pose = stamped.pose
            yaw = yaw_from_quaternion(
                pose.orientation.x, pose.orientation.y,
                pose.orientation.z, pose.orientation.w)
            points.append((pose.position.x, pose.position.y, yaw))

        summary = analyze_path(points)
        if not summary.segments:
            return

        # Nav2 每次重规划都会发 /plan，内容没变就不重复刷屏。
        signature = (
            round(summary.total_length_m, 3),
            round(summary.net_dx_m, 2),
            round(summary.net_dy_m, 2),
            len(points),
        )
        if signature == self._last_signature:
            return
        self._last_signature = signature
        self._last_print_s = now_s

        self._print_path(msg, points, summary)

    def _print_path(self, msg: Path, points, summary) -> None:
        bar = "=" * 74
        print(f"\n{bar}", flush=True)
        print(f" 全局路径  frame={msg.header.frame_id or '未标注'}  "
              f"点数={len(points)}  总长={summary.total_length_m:.3f} m", flush=True)
        print(bar, flush=True)

        if self.print_segments:
            keep = thin_indices(len(summary.segments), self.max_rows)
            print(f" {'#':>3}  {'累计(m)':>8}  {'段长(m)':>8}  "
                  f"{'航向':>8}  {'dx(m)':>8}  {'dy(m)':>8}  {'dyaw':>8}",
                  flush=True)
            for index in keep:
                segment = summary.segments[index]
                print(f" {segment.index:>3}  {segment.cumulative_m:>8.3f}  "
                      f"{segment.step_m:>8.3f}  {segment.heading_deg:>+7.1f}°  "
                      f"{segment.dx_m:>+8.3f}  {segment.dy_m:>+8.3f}  "
                      f"{segment.dyaw_deg:>+7.1f}°", flush=True)
            if len(keep) < len(summary.segments):
                print(f" …（共 {len(summary.segments)} 段，已抽稀显示，"
                      f"调 max_rows 可看全）", flush=True)
            print("-" * 74, flush=True)

        print(f" 净位移   dx={summary.net_dx_m:+.3f} m  dy={summary.net_dy_m:+.3f} m"
              f"  |Δ|={summary.net_distance_m:.3f} m", flush=True)
        print(f" 转向     净航向变化={summary.net_turn_deg:+.1f}°  "
              f"总转向量={summary.total_turn_deg:.1f}°", flush=True)
        width, height = summary.bounding_box_m
        print(f" 包围盒   宽 {width:.3f} m  长 {height:.3f} m", flush=True)
        if summary.total_length_m > 1e-6:
            print(f" 绕行率   总长/净位移 = "
                  f"{summary.total_length_m / max(summary.net_distance_m, 1e-9):.2f}",
                  flush=True)
        print(bar + "\n", flush=True)


def main() -> None:
    rclpy.init()
    node = None
    try:
        node = PlanPrinter()
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException,
            RCLError):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
