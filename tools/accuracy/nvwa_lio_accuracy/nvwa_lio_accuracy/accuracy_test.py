#!/usr/bin/env python3
"""雷达里程计精度测试（纯观测，不控制任何执行机构）。

三种方法由 YAML 的 `method` 选择：

  linear    卷尺量出固定距离，推车直线走完，比端点位移与真值
  loop      沿矩形推一圈回到起点，比闭环误差
  rotation  原地转 360°，比解卷绕后的累计航向

设计原则
--------
* **只订阅，不发布控制量。** 这个包不会产生任何速度指令，接不接底盘都安全。
* **没有真值就不给误差。** 真值要人手工量并填进 YAML；没填就打印
  "未提供真值"，不会拿里程计自己的数字互相印证。
* 换方法只改 YAML，不改代码。

用法
----
    ros2 launch nvwa_lio_accuracy accuracy_test.launch.py method:=linear
    # 或直接跑节点，用默认 YAML
    ros2 run nvwa_lio_accuracy accuracy_test --ros-args --params-file <yaml>

开始时按回车（或 `ros2 service call /accuracy_test/start std_srvs/srv/Trigger`），
结束时再按回车（自动静止检测也会停）。
"""

from __future__ import annotations

import math
import select
import sys
import threading
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger

from nvwa_lio_accuracy.track_math import (
    Track,
    format_report,
    is_still,
    yaw_from_quaternion,
)

METHODS = ("linear", "loop", "rotation")

INSTRUCTIONS = {
    "linear": [
        "用卷尺在地上量出直线距离（默认 5 m），两端做标记",
        "把车放在起点，车头对准终点方向",
        "按回车开始 → 沿直线推到终点 → 再按回车结束",
        "把量出来的实际距离填进 YAML 的 ground_truth_length_m",
    ],
    "loop": [
        "在地上标一个矩形（例如 3 m × 2 m），四角做标记",
        "把车放在起点，记录朝向",
        "按回车开始 → 沿矩形走一圈回到起点、朝向复原 → 再按回车结束",
        "真值就是起点本身，不需要额外量",
    ],
    "rotation": [
        "把车放在地上，在车头正前方放一个标记物",
        "按回车开始 → 原地转整整一圈回到原朝向 → 再按回车结束",
        "真值是 360°，不需要额外量",
    ],
}


class AccuracyTest(Node):
    def __init__(self) -> None:
        super().__init__("accuracy_test")

        self.declare_parameter("method", "linear")
        self.declare_parameter("odom_topic", "/odometry")
        self.declare_parameter("ground_truth_length_m", 0.0)
        self.declare_parameter("ground_truth_yaw_deg", 360.0)
        self.declare_parameter("auto_stop_on_still", True)
        self.declare_parameter("still_eps_mps", 0.02)
        self.declare_parameter("still_eps_rps", 0.02)
        self.declare_parameter("still_window_s", 1.5)
        self.declare_parameter("min_motion_to_stop_m", 0.5)
        self.declare_parameter("min_rotation_to_stop_deg", 30.0)
        self.declare_parameter("print_period_s", 0.5)
        self.declare_parameter("odom_timeout_s", 2.0)
        # 默认**不**依赖回车。
        #
        # 之前的默认值是 True，实测在 `ros2 launch` 下按回车毫无反应：
        # launch 给子进程的 stdin 未必是可交互终端，select() 判定不可读时
        # 代码仍然去阻塞 readline()，看起来就是"卡住没反应"。
        # 现在的默认行为：收到里程计即开始记录，静止后自动结束并出报告，
        # 全程不需要任何按键（需要手动控制时用 service 或改成 true）。
        self.declare_parameter("require_enter_key", False)
        self.declare_parameter("output_csv", "")

        self.method = str(self.get_parameter("method").value).strip()
        if self.method not in METHODS:
            self.get_logger().fatal(
                f"method={self.method!r} 不支持，只能是 {METHODS}")
            raise SystemExit(2)

        self.truth_length_m = float(
            self.get_parameter("ground_truth_length_m").value)
        self.truth_yaw_deg = float(
            self.get_parameter("ground_truth_yaw_deg").value)
        self.auto_stop = bool(self.get_parameter("auto_stop_on_still").value)
        self.still_eps_mps = float(self.get_parameter("still_eps_mps").value)
        self.still_eps_rps = float(self.get_parameter("still_eps_rps").value)
        self.still_window_s = float(self.get_parameter("still_window_s").value)
        self.min_motion_to_stop_m = float(
            self.get_parameter("min_motion_to_stop_m").value)
        self.min_rotation_to_stop_deg = float(
            self.get_parameter("min_rotation_to_stop_deg").value)
        self.print_period_s = float(self.get_parameter("print_period_s").value)
        self.odom_timeout_s = float(self.get_parameter("odom_timeout_s").value)
        self.require_enter = bool(
            self.get_parameter("require_enter_key").value)
        self.output_csv = str(self.get_parameter("output_csv").value)

        self.track = Track()
        self.running = False
        self.finished = False
        self.last_odom_s = None
        # 里程计的**到达**时刻用单调时钟单独记：用它判断流，
        # 才不会被仿真时间或时间戳跳变干扰。
        self.last_arrival_s = None
        self._last_printed_duration = None
        self._lock = threading.Lock()

        odom_topic = str(self.get_parameter("odom_topic").value)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 50)

        self.create_service(Trigger, "accuracy_test/start", self._srv_start)
        self.create_service(Trigger, "accuracy_test/stop", self._srv_stop)
        self.create_service(Trigger, "accuracy_test/report", self._srv_report)

        self.create_timer(self.print_period_s, self._on_timer)
        # 只有真终端上才起键盘线程。launch 下 stdin 常常不是 tty，
        # 那时读键盘永远不会被触发，起线程只会浪费一个阻塞的线程。
        if self.require_enter and not sys.stdin.isatty():
            print("⚠ require_enter_key=true 但当前 stdin 不是终端，"
                  "已自动改为「收到里程计即开始」。\n"
                  "  要用回车控制，请直接在终端里 ros2 run，"
                  "或用 service: ros2 service call /accuracy_test/start "
                  "std_srvs/srv/Trigger", flush=True)
            self.require_enter = False
        if self.require_enter:
            threading.Thread(target=self._keyboard_loop, daemon=True).start()

        self._print_banner(odom_topic)

    # ---- 打印 ----

    def _print_banner(self, odom_topic: str) -> None:
        bar = "=" * 62
        truth = {
            "linear": f"{self.truth_length_m:.3f} m" if self.truth_length_m > 0
            else "未提供（请在 YAML 里填 ground_truth_length_m）",
            "loop": "回到起点",
            "rotation": f"{self.truth_yaw_deg:.1f}°",
        }[self.method]
        print(f"\n{bar}", flush=True)
        print(f" 雷达里程计精度测试   方法: {self.method.upper()}", flush=True)
        print(bar, flush=True)
        print(f" 里程计话题 : {odom_topic}", flush=True)
        print(f" 真值       : {truth}", flush=True)
        print("", flush=True)
        for index, step in enumerate(INSTRUCTIONS[self.method], start=1):
            print(f"  {index}. {step}", flush=True)
        print("", flush=True)
        if self.require_enter:
            print(" 按 [回车] 开始（也可用 service 触发）", flush=True)
        else:
            print(" 自动模式：收到里程计即开始记录，静止 "
                  f"{self.still_window_s:.1f}s 后自动结束并出报告。", flush=True)
            print(" 想手动控制：ros2 service call /accuracy_test/stop "
                  "std_srvs/srv/Trigger", flush=True)
        print(bar + "\n", flush=True)

    def _keyboard_loop(self) -> None:
        while rclpy.ok():
            try:
                ready, _, _ = select.select([sys.stdin], [], [], 0.2)
            except (OSError, ValueError):
                # 没有可交互终端时安静退出，别因为读不到键盘就崩
                return
            if not ready:
                continue
            line = sys.stdin.readline()
            if not line:
                # EOF：stdin 被关掉了，继续循环只会空转占 CPU
                return
            with self._lock:
                if self.running:
                    self._stop("用户按回车")
                else:
                    self._start("用户按回车")

    # ---- 服务 ----

    def _srv_start(self, _request, response):
        with self._lock:
            message = self._start("service")
        response.success = True
        response.message = message
        return response

    def _srv_stop(self, _request, response):
        with self._lock:
            message = self._stop("service")
        response.success = True
        response.message = message
        return response

    def _srv_report(self, _request, response):
        with self._lock:
            response.success = self.track.count >= 2
            response.message = "\n".join(self._report_lines())
        return response

    # ---- 采样 ----

    def _on_odom(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        yaw = yaw_from_quaternion(
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w)
        # 时间用消息自己的 stamp：用本机时钟会把网络抖动算成运动。
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now_s = stamp if stamp > 0 else self.get_clock().now().nanoseconds * 1e-9

        with self._lock:
            self.last_odom_s = now_s
            self.last_arrival_s = time.monotonic()
            if not self.running:
                if not self.require_enter and not self.finished:
                    self._start("收到里程计")
                else:
                    return
            self.track.add(now_s, pose.position.x, pose.position.y, yaw)

    # ---- 状态机 ----

    def _start(self, why: str) -> str:
        self.track.reset()
        self.running = True
        self.finished = False
        self._last_printed_duration = None
        print(f"\n▶ 开始记录（{why}）", flush=True)
        if self.method == "rotation":
            print("  原地旋转，尽量匀速、不要走走停停", flush=True)
        return "started"

    def _stop(self, why: str) -> str:
        if not self.running:
            return "not running"
        self.running = False
        self.finished = True
        self._print_result(why)
        return "stopped"

    def print_final_report(self) -> None:
        """退出时兜底出报告：直接 Ctrl-C 也不该白跑一趟。"""
        with self._lock:
            if self.finished:
                return  # 已经出过报告
            if self.track.count < 2:
                return  # 压根没数据，别刷屏
            self.running = False
            self.finished = True
            self._print_result("程序退出")

    def _report_lines(self) -> list[str]:
        return format_report(
            self.track, self.method,
            truth_length_m=self.truth_length_m,
            truth_yaw_deg=self.truth_yaw_deg)

    def _print_result(self, why: str) -> None:
        bar = "-" * 62
        print(f"\n{bar}", flush=True)
        print(f" 结果   方法={self.method}   结束原因: {why}", flush=True)
        print(bar, flush=True)
        if self.track.count < 2:
            print(" 样本不足，无法计算。里程计话题有没有数据？", flush=True)
            print(bar + "\n", flush=True)
            return
        for line in self._report_lines():
            print(f" {line}", flush=True)

        # 常见误操作：还没按开始车就已经在动了。此时位移从按下那一刻起算，
        # 会系统性偏小，看起来像"里程计少算了"，其实是用测法的问题。
        started_moving = (
            self.track.initial_angular_rps()
            > max(self.still_eps_rps, 1e-3)
            if self.method == "rotation"
            else self.track.initial_speed() > max(self.still_eps_mps, 1e-3))
        if started_moving:
            print("", flush=True)
            print(" ⚠ 记录开始时车已经在动，本次位移从按下开始那一刻起算，",
                  flush=True)
            print("   会比实际走过的路程短。下次请**先开始、再推车**。",
                  flush=True)
        print(bar, flush=True)
        print(" 注意：这是上位机侧的里程计自洽性结果，不含任何执行机构验证。",
              flush=True)
        print(bar + "\n", flush=True)
        self._maybe_write_csv()

    def _maybe_write_csv(self) -> None:
        if not self.output_csv:
            return
        try:
            with open(self.output_csv, "w", encoding="utf-8") as handle:
                handle.write("t,x,y,yaw_rad\n")
                for sample in self.track.samples:
                    handle.write(
                        f"{sample.t:.9f},{sample.x:.6f},"
                        f"{sample.y:.6f},{sample.yaw:.9f}\n")
            print(f" 轨迹已写入 {self.output_csv}\n", flush=True)
        except OSError as error:
            print(f" 写 CSV 失败: {error}\n", flush=True)

    # ---- 周期任务 ----

    def _on_timer(self) -> None:
        with self._lock:
            if not self.running:
                return
            if self.last_odom_s is None or self.last_arrival_s is None:
                print("  等待里程计数据…（话题名对吗？点云在跑吗？）", flush=True)
                return

            # **断流必须结束测试**：里程计停了还继续记录，等于把最后一位
            # 置当作"车不动了"，会悄悄产出一个假结果，而且永远不会自动停。
            silent_s = time.monotonic() - self.last_arrival_s
            if silent_s > self.odom_timeout_s:
                print(f"\n  里程计已 {silent_s:.1f} s 没有数据，结束本次记录。",
                      flush=True)
                self._stop("里程计断流")
                return

            # 数据没推进就不重复刷屏（数据冻结时最容易刷出一屏一样的行）
            if self._last_printed_duration is not None and \
                    abs(self.track.duration - self._last_printed_duration) < 1e-9:
                return
            self._last_printed_duration = self.track.duration

            dx, dy, norm = self.track.displacement()
            if self.method == "rotation":
                turned = math.degrees(self.track.yaw_total)
                print(f"[{self.track.duration:6.1f}s] 累计航向 {turned:+7.1f}°  "
                      f"位移 {norm:.3f} m", flush=True)
            else:
                print(f"[{self.track.duration:6.1f}s] 路径 {self.track.path_length:6.3f} m  "
                      f"位移 {norm:6.3f} m  (dx={dx:+.3f}, dy={dy:+.3f})",
                      flush=True)

            if not self.auto_stop:
                return
            # 静止自动停止：必须先确认真的动过，否则一开局就被判"静止"。
            moved_enough = (
                abs(math.degrees(self.track.yaw_total))
                >= self.min_rotation_to_stop_deg
                if self.method == "rotation"
                else self.track.path_length >= self.min_motion_to_stop_m)
            if moved_enough and is_still(
                    self.track,
                    eps_linear_mps=self.still_eps_mps,
                    eps_angular_rps=self.still_eps_rps,
                    window_s=self.still_window_s):
                self._stop("自动检测到已静止")


def main() -> None:
    rclpy.init()
    node = None
    try:
        node = AccuracyTest()
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException,
            RCLError):
        # Ctrl-C / 被 kill / rclpy 关停都属于正常退出，不该抛栈。
        # RCLError: SIGTERM 时 rclpy 自己的信号处理会先 shutdown context，
        # 随后 spin 的 wait set 失效抛 RCLError——这是正常的退出路径。
        pass
    finally:
        if node is not None:
            # 直接 Ctrl-C 结束也要把结果打出来，否则这一趟白推了
            try:
                node.print_final_report()
            except Exception:  # noqa: BLE001 - 退出路径不能因为打印失败而抛栈
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
