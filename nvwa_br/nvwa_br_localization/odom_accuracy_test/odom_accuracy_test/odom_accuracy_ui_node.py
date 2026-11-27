#!/usr/bin/env python3
import argparse
import csv
import math
import os
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, List, Optional, Tuple

import matplotlib
import matplotlib.font_manager as fm
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button, TextBox
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


# ---- 本仓库定制（留痕）--------------------------------------------------
# 标题、自动开始延时、误差判级阈值。集中在这里，改行为不用翻整份文件。
UI_TITLE = 'MEIC_nvwa 雷达精度测试'

# 启动后多少秒内没有任何按键就自动开始采集。
AUTO_START_DELAY_S = 5.0

# 旋转误差判级（度）：<= GOOD 绿色，<= FAIR 黄色，否则红色。
ANGLE_ERR_GOOD_DEG = 2.0
ANGLE_ERR_FAIR_DEG = 5.0
# 距离误差判级（占真值百分比）：<= GOOD 绿，<= FAIR 黄，否则红。
DIST_ERR_GOOD_PCT = 1.0
DIST_ERR_FAIR_PCT = 3.0
# ------------------------------------------------------------------------


def wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def signed_angle_error(measured_deg: float, target_deg: float) -> float:
    """方向感知的角度误差。

    只看大小会掉进两个坑：

    * 目标 360°、实际转到 +358°，直接相减得 -2°，这个是对的；
    * 但同一个动作如果**逆时针**转到 -358°，直接相减得 -718°，
      完全是垃圾数字——方向反了，目标值也要跟着反号。

    所以这里按实测转角的符号决定目标值的符号：

        实际 +358°（顺时针），目标 ±360° -> -2.0°   （少转 2 度）
        实际 -358°（逆时针），目标 ±360° -> +2.0°   （少转 2 度，方向相反）
    """
    if abs(target_deg) < 1e-9:
        return measured_deg
    if abs(measured_deg) < 1e-9:
        return -abs(target_deg)
    target = math.copysign(abs(target_deg), measured_deg)
    return measured_deg - target


def rotation_direction(measured_deg: float) -> str:
    if measured_deg > 0.05:
        return '顺时针'
    if measured_deg < -0.05:
        return '逆时针'
    return '未转动'


def grade_color(abs_error: float, good: float, fair: float) -> str:
    """绿=合格，黄=勉强，红=不合格。一眼就能看出误差档次。"""
    if abs_error <= good:
        return '#7CFC8A'
    if abs_error <= fair:
        return '#FFD166'
    return '#FF7373'


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def configure_cjk_font() -> str:
    """Use a CJK-capable font when available; otherwise keep Matplotlib default."""
    candidates = [
        'Noto Sans CJK SC', 'Noto Sans CJK JP', 'Source Han Sans CN',
        'WenQuanYi Micro Hei', 'Microsoft YaHei', 'SimHei',
    ]
    installed = {f.name for f in fm.fontManager.ttflist}
    for name in candidates:
        if name in installed:
            matplotlib.rcParams['font.sans-serif'] = [name, 'DejaVu Sans']
            matplotlib.rcParams['axes.unicode_minus'] = False
            return name
    matplotlib.rcParams['axes.unicode_minus'] = False
    return 'DejaVu Sans (fallback)'


def configure_large_ui_fonts(scale: float = 1.0) -> None:
    """Large, readable defaults for field testing on a laptop screen."""
    scale = max(0.8, min(float(scale), 2.5))
    matplotlib.rcParams.update({
        'font.size': 15 * scale,
        'axes.titlesize': 18 * scale,
        'axes.labelsize': 15 * scale,
        'xtick.labelsize': 13 * scale,
        'ytick.labelsize': 13 * scale,
        'legend.fontsize': 13 * scale,
        'figure.titlesize': 20 * scale,
    })


def maximize_figure_window(fig) -> None:
    """Best-effort maximize across Qt/Tk backends without making it mandatory."""
    try:
        manager = fig.canvas.manager
        window = getattr(manager, 'window', None)
        if window is None:
            return
        if hasattr(window, 'showMaximized'):
            window.showMaximized()
        elif hasattr(window, 'state'):
            window.state('zoomed')
    except Exception:
        pass


@dataclass
class OdomSample:
    wall_time: float
    stamp: float
    x: float
    y: float
    z: float
    yaw: float
    vx: float
    vy: float
    wz: float
    cmd_vx: float = 0.0
    cmd_vy: float = 0.0
    cmd_wz: float = 0.0


@dataclass
class Snapshot:
    collecting: bool = False
    odom_connected: bool = False
    cmd_connected: bool = False
    odom_hz: float = 0.0
    odom_age: float = float('inf')
    odom_publishers: int = 0
    cmd_publishers: int = 0
    nodes: List[str] = field(default_factory=list)
    topics: List[str] = field(default_factory=list)
    services: List[str] = field(default_factory=list)
    samples: List[OdomSample] = field(default_factory=list)
    path_length: float = 0.0
    total_yaw: float = 0.0
    start: Optional[OdomSample] = None
    target_distance: Optional[float] = None
    target_angle_deg: Optional[float] = None


class OdomDashboardNode(Node):
    def __init__(self, odom_topic: str, cmd_topic: str, max_points: int, namespace_filter: str):
        super().__init__('odom_accuracy_dashboard')
        self.odom_topic = odom_topic
        self.cmd_topic = cmd_topic
        self.max_points = max(200, max_points)
        self.namespace_filter = namespace_filter.strip()

        self.lock = threading.RLock()
        self.collecting = False
        self.samples: Deque[OdomSample] = deque(maxlen=self.max_points)
        self.start_sample: Optional[OdomSample] = None
        self.prev_sample: Optional[OdomSample] = None
        self.path_length = 0.0
        self.total_yaw = 0.0
        self.target_distance: Optional[float] = None
        self.target_angle_deg: Optional[float] = None

        self.latest_cmd = (0.0, 0.0, 0.0)
        self.last_odom_wall = 0.0
        self.odom_arrivals: Deque[float] = deque(maxlen=80)
        self.last_terminal_print = 0.0

        self.graph_nodes: List[str] = []
        self.graph_topics: List[str] = []
        self.graph_services: List[str] = []
        self.odom_publishers = 0
        self.cmd_publishers = 0

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=30,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.odom_callback, qos)
        self.cmd_sub = self.create_subscription(Twist, cmd_topic, self.cmd_callback, qos)
        self.graph_timer = self.create_timer(1.0, self.refresh_graph)

        self.get_logger().info(f'Odometry dashboard: odom={odom_topic}, cmd={cmd_topic}')

    def cmd_callback(self, msg: Twist) -> None:
        with self.lock:
            self.latest_cmd = (msg.linear.x, msg.linear.y, msg.angular.z)

    def odom_callback(self, msg: Odometry) -> None:
        now_wall = time.monotonic()
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        t = msg.twist.twist
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = self.get_clock().now().nanoseconds * 1e-9

        with self.lock:
            cmd_vx, cmd_vy, cmd_wz = self.latest_cmd
            s = OdomSample(
                wall_time=now_wall,
                stamp=stamp,
                x=p.x,
                y=p.y,
                z=p.z,
                yaw=quat_to_yaw(q.x, q.y, q.z, q.w),
                vx=t.linear.x,
                vy=t.linear.y,
                wz=t.angular.z,
                cmd_vx=cmd_vx,
                cmd_vy=cmd_vy,
                cmd_wz=cmd_wz,
            )
            self.last_odom_wall = now_wall
            self.odom_arrivals.append(now_wall)

            if not self.collecting:
                return

            if self.start_sample is None:
                self.start_sample = s
                self.prev_sample = s
                self.samples.clear()
                self.samples.append(s)
                self.path_length = 0.0
                self.total_yaw = 0.0
                print(
                    f'\n[UI] 起点锁定 x={s.x:.4f} m, y={s.y:.4f} m, '
                    f'yaw={math.degrees(s.yaw):.2f} deg'
                )
                return

            if self.prev_sample is not None:
                self.path_length += math.hypot(s.x - self.prev_sample.x, s.y - self.prev_sample.y)
                self.total_yaw += wrap_to_pi(s.yaw - self.prev_sample.yaw)
            self.prev_sample = s
            self.samples.append(s)

            if now_wall - self.last_terminal_print >= 1.0:
                self.last_terminal_print = now_wall
                m = self.compute_metrics_unlocked(s)
                speed = math.hypot(s.vx, s.vy)
                cmd_speed = math.hypot(s.cmd_vx, s.cmd_vy)
                print(
                    f'[UI] 前向 {m["forward"]:+.3f} m | 横漂 {m["lateral"]:+.3f} m | '
                    f'路径 {self.path_length:.3f} m | yaw {math.degrees(self.total_yaw):+.2f}° | '
                    f'速度 {speed:.3f}/{cmd_speed:.3f} m/s(实测/指令)'
                )

    def compute_metrics_unlocked(self, s: OdomSample):
        if self.start_sample is None:
            return {'forward': 0.0, 'lateral': 0.0, 'displacement': 0.0}
        dx = s.x - self.start_sample.x
        dy = s.y - self.start_sample.y
        c = math.cos(self.start_sample.yaw)
        sn = math.sin(self.start_sample.yaw)
        forward = c * dx + sn * dy
        lateral = -sn * dx + c * dy
        return {
            'forward': forward,
            'lateral': lateral,
            'displacement': math.hypot(dx, dy),
        }

    def refresh_graph(self) -> None:
        try:
            nodes = []
            for name, namespace in self.get_node_names_and_namespaces():
                full = (namespace.rstrip('/') + '/' + name).replace('//', '/')
                if not full.startswith('/'):
                    full = '/' + full
                nodes.append(full)

            topics = [name for name, _types in self.get_topic_names_and_types()]
            services = [name for name, _types in self.get_service_names_and_types()]
            odom_pubs = len(self.get_publishers_info_by_topic(self.odom_topic))
            cmd_pubs = len(self.get_publishers_info_by_topic(self.cmd_topic))

            with self.lock:
                self.graph_nodes = sorted(nodes)
                self.graph_topics = sorted(topics)
                self.graph_services = sorted(services)
                self.odom_publishers = odom_pubs
                self.cmd_publishers = cmd_pubs
        except Exception as exc:
            self.get_logger().warning(f'ROS graph refresh failed: {exc}')

    def set_collecting(self, value: bool) -> None:
        with self.lock:
            self.collecting = value

    def reset_test(self) -> None:
        with self.lock:
            self.samples.clear()
            self.start_sample = None
            self.prev_sample = None
            self.path_length = 0.0
            self.total_yaw = 0.0
            self.last_terminal_print = 0.0

    def set_targets(self, distance: Optional[float], angle_deg: Optional[float]) -> None:
        with self.lock:
            self.target_distance = distance
            self.target_angle_deg = angle_deg

    def snapshot(self) -> Snapshot:
        with self.lock:
            now = time.monotonic()
            if len(self.odom_arrivals) >= 2:
                span = self.odom_arrivals[-1] - self.odom_arrivals[0]
                odom_hz = (len(self.odom_arrivals) - 1) / span if span > 1e-6 else 0.0
            else:
                odom_hz = 0.0
            age = now - self.last_odom_wall if self.last_odom_wall > 0.0 else float('inf')
            return Snapshot(
                collecting=self.collecting,
                odom_connected=self.odom_publishers > 0 and age < 2.0,
                cmd_connected=self.cmd_publishers > 0,
                odom_hz=odom_hz,
                odom_age=age,
                odom_publishers=self.odom_publishers,
                cmd_publishers=self.cmd_publishers,
                nodes=list(self.graph_nodes),
                topics=list(self.graph_topics),
                services=list(self.graph_services),
                samples=list(self.samples),
                path_length=self.path_length,
                total_yaw=self.total_yaw,
                start=self.start_sample,
                target_distance=self.target_distance,
                target_angle_deg=self.target_angle_deg,
            )

    def export_csv(self, output_dir: str) -> Optional[str]:
        snap = self.snapshot()
        if not snap.samples or snap.start is None:
            return None
        os.makedirs(output_dir, exist_ok=True)
        path = os.path.join(output_dir, time.strftime('odom_ui_%Y%m%d_%H%M%S.csv'))
        start = snap.start
        with open(path, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow([
                'time_s', 'x_abs_m', 'y_abs_m', 'x_forward_m', 'y_lateral_m',
                'yaw_abs_deg', 'yaw_change_deg', 'speed_mps', 'cmd_speed_mps',
                'wz_degps', 'cmd_wz_degps',
            ])
            accum_yaw = 0.0
            prev_yaw = start.yaw
            for s in snap.samples:
                accum_yaw += wrap_to_pi(s.yaw - prev_yaw)
                prev_yaw = s.yaw
                dx = s.x - start.x
                dy = s.y - start.y
                c = math.cos(start.yaw)
                sn = math.sin(start.yaw)
                forward = c * dx + sn * dy
                lateral = -sn * dx + c * dy
                w.writerow([
                    f'{s.stamp - start.stamp:.6f}', f'{s.x:.6f}', f'{s.y:.6f}',
                    f'{forward:.6f}', f'{lateral:.6f}', f'{math.degrees(s.yaw):.6f}',
                    f'{math.degrees(accum_yaw):.6f}', f'{math.hypot(s.vx, s.vy):.6f}',
                    f'{math.hypot(s.cmd_vx, s.cmd_vy):.6f}', f'{math.degrees(s.wz):.6f}',
                    f'{math.degrees(s.cmd_wz):.6f}',
                ])
        return path


class DashboardUI:
    def __init__(self, node: OdomDashboardNode, output_dir: str, ui_hz: float, font_scale: float, maximize: bool):
        self.node = node
        self.output_dir = os.path.expanduser(output_dir)
        self.ui_hz = max(2.0, min(ui_hz, 30.0))
        self.maximize = bool(maximize)
        self.last_saved = '未保存'
        self.status_message = '点击“开始采集”，第一帧里程计会自动设为原点。'

        self.font_name = configure_cjk_font()
        self.font_scale = max(0.85, min(font_scale, 2.0))
        configure_large_ui_fonts(self.font_scale)
        plt.style.use('dark_background')

        # The old UI devoted too much screen area to small text.  This version
        # uses six large metric cards plus three large plotting/status panels.
        self.fig = plt.figure(figsize=(20.0, 11.2))
        self.fig.canvas.manager.set_window_title(UI_TITLE)
        self.fig.suptitle(UI_TITLE,
                          fontsize=22 * self.font_scale, fontweight='bold',
                          y=0.985,
                          )

        gs = self.fig.add_gridspec(
            16, 24, left=0.035, right=0.985, top=0.945, bottom=0.155,
            hspace=1.15, wspace=0.85,
        )

        # Six large metric cards.
        self.card_axes = []
        self.card_labels = []
        self.card_values = []
        card_titles = ['ODOM 状态', '前向位移', '横向漂移', '速度 实测 / 指令', '距离误差', '航向 / 角度误差']
        for i, title in enumerate(card_titles):
            ax = self.fig.add_subplot(gs[0:3, i * 4:(i + 1) * 4])
            ax.set_xticks([]); ax.set_yticks([])
            ax.set_facecolor('#111111')
            for spine in ax.spines.values():
                spine.set_linewidth(1.4)
                spine.set_color('#505050')
            label = ax.text(
                0.5, 0.78, title, transform=ax.transAxes,
                ha='center', va='center', fontsize=14.5 * self.font_scale,
                fontweight='bold', color='#cfcfcf',
            )
            value = ax.text(
                0.5, 0.40, '--', transform=ax.transAxes,
                ha='center', va='center', fontsize=29 * self.font_scale,
                fontweight='bold', color='white',
            )
            self.card_axes.append(ax)
            self.card_labels.append(label)
            self.card_values.append(value)

        # Main plots: XY gets most of the screen; speed/yaw are still large.
        #
        # 底部原来是三块面板（连接统计 / 关键节点 / 关键话题），信息互相重复，
        # 把绘图区挤得很矮。实车反馈"下边一大堆东西太多"，压成一条状态栏，
        # 省下来的行全部还给轨迹图。
        self.ax_xyz = self.fig.add_subplot(gs[3:13, 0:14], projection='3d')
        self.ax_speed = self.fig.add_subplot(gs[3:8, 14:24])
        self.ax_yaw = self.fig.add_subplot(gs[8:13, 14:24])

        self.ax_status = self.fig.add_subplot(gs[13:16, 0:24])
        self.ax_status.set_xticks([]); self.ax_status.set_yticks([])
        self.ax_status.set_facecolor('#0d0d0d')
        for spine in self.ax_status.spines.values():
            spine.set_color('#404040')
            spine.set_linewidth(1.2)

        self.status_text = self.ax_status.text(
            0.012, 0.88, '', va='top', ha='left',
            fontsize=15.5 * self.font_scale, fontweight='bold',
            transform=self.ax_status.transAxes, linespacing=1.6,
        )

        self.xyz_line, = self.ax_xyz.plot([], [], [], linewidth=3.6, label='三维轨迹')
        self.xyz_current, = self.ax_xyz.plot([], [], [], marker='o', markersize=12,
                                            linestyle='None', label='当前位置')
        self.heading_line, = self.ax_xyz.plot([], [], [], linewidth=3.4, label='车头方向')
        self.ax_xyz.plot([0.0], [0.0], [0.0], marker='x', markersize=14,
                         markeredgewidth=2.6, linestyle='None', label='起点')
        self.ax_xyz.set_title('三维里程计轨迹（鼠标拖动旋转 / 滚轮缩放）',
                              fontsize=19 * self.font_scale, fontweight='bold', pad=10)
        self.ax_xyz.set_xlabel('前向 X (m)', fontsize=15 * self.font_scale, labelpad=10)
        self.ax_xyz.set_ylabel('横向 Y (m)', fontsize=15 * self.font_scale, labelpad=10)
        self.ax_xyz.set_zlabel('高度 Z (m)', fontsize=15 * self.font_scale, labelpad=10)
        self.ax_xyz.tick_params(labelsize=12.5 * self.font_scale, pad=3)
        self.ax_xyz.grid(True, alpha=0.24, linewidth=0.9)
        self.ax_xyz.view_init(elev=24, azim=-58)
        try:
            self.ax_xyz.set_proj_type('persp')
            self.ax_xyz.set_box_aspect((1.25, 1.0, 0.65))
        except Exception:
            pass
        self.ax_xyz.legend(loc='upper right', fontsize=12.5 * self.font_scale, framealpha=0.75)

        self.speed_meas, = self.ax_speed.plot([], [], linewidth=3.4, label='实测速度')
        self.speed_cmd, = self.ax_speed.plot([], [], linewidth=3.0, linestyle='--', label='指令速度')
        self.ax_speed.set_title('线速度跟踪', fontsize=18 * self.font_scale, fontweight='bold', pad=8)
        self.ax_speed.set_xlabel('时间 (s)', fontsize=14.5 * self.font_scale)
        self.ax_speed.set_ylabel('m/s', fontsize=14.5 * self.font_scale)
        self.ax_speed.tick_params(labelsize=13 * self.font_scale)
        self.ax_speed.grid(True, alpha=0.28, linewidth=1.0)
        self.ax_speed.legend(loc='upper right', fontsize=13 * self.font_scale, framealpha=0.8)

        self.yaw_line, = self.ax_yaw.plot([], [], linewidth=3.4, label='累计航向')
        self.ax_yaw.set_title('累计航向变化', fontsize=18 * self.font_scale, fontweight='bold', pad=8)
        self.ax_yaw.set_xlabel('时间 (s)', fontsize=14.5 * self.font_scale)
        self.ax_yaw.set_ylabel('deg', fontsize=14.5 * self.font_scale)
        self.ax_yaw.tick_params(labelsize=13 * self.font_scale)
        self.ax_yaw.grid(True, alpha=0.28, linewidth=1.0)

        # 自动开始的状态必须先于 FuncAnimation 建好：
        # 第一帧可能在 show() 之前的任何一次 draw 里就被调到。
        self._t_launch = time.monotonic()
        self._auto_started = False
        self._build_controls()
        self.animation = FuncAnimation(
            self.fig, self.update, interval=1000.0 / self.ui_hz,
            cache_frame_data=False,
        )
        self.fig.canvas.mpl_connect('close_event', self.on_close)
        # 键盘快捷键：不用去点那几个按钮（实车戴手套点不准）。
        self.fig.canvas.mpl_connect('key_press_event', self.on_key)

    def _build_controls(self):
        # Large field-friendly controls.  Text boxes keep labels above them so
        # the editable area itself remains big and easy to read.
        y = 0.035
        h = 0.072
        self.ax_start = self.fig.add_axes([0.035, y, 0.082, h])
        self.ax_pause = self.fig.add_axes([0.123, y, 0.067, h])
        self.ax_reset = self.fig.add_axes([0.196, y, 0.095, h])
        self.ax_view = self.fig.add_axes([0.297, y, 0.090, h])
        self.ax_save = self.fig.add_axes([0.393, y, 0.085, h])
        self.ax_dist = self.fig.add_axes([0.535, y, 0.115, h])
        self.ax_angle = self.fig.add_axes([0.710, y, 0.115, h])
        self.ax_apply = self.fig.add_axes([0.840, y, 0.110, h])

        button_color = '#2a3038'
        button_hover = '#39424d'
        self.btn_start = Button(self.ax_start, '开始采集', color=button_color, hovercolor=button_hover)
        self.btn_pause = Button(self.ax_pause, '暂停', color=button_color, hovercolor=button_hover)
        self.btn_reset = Button(self.ax_reset, '归零 / 新测试', color=button_color, hovercolor=button_hover)
        self.btn_view = Button(self.ax_view, '重置视角', color=button_color, hovercolor=button_hover)
        self.btn_save = Button(self.ax_save, '保存 CSV', color=button_color, hovercolor=button_hover)
        self.box_distance = TextBox(self.ax_dist, '距离真值(m)  ', initial='', color='#15191f', hovercolor='#1d232b')
        self.box_angle = TextBox(self.ax_angle, '角度真值(°)  ', initial='', color='#15191f', hovercolor='#1d232b')
        self.btn_apply = Button(self.ax_apply, '应用真值', color=button_color, hovercolor=button_hover)

        control_font = 15.0 * self.font_scale
        for btn in (self.btn_start, self.btn_pause, self.btn_reset, self.btn_view, self.btn_save, self.btn_apply):
            btn.label.set_fontsize(control_font)
            btn.label.set_fontweight('bold')
            btn.label.set_color('#e4e8ed')
            for spine in btn.ax.spines.values():
                spine.set_color('#4a535e')
                spine.set_linewidth(1.0)
        for box in (self.box_distance, self.box_angle):
            box.label.set_fontsize(13.5 * self.font_scale)
            box.label.set_fontweight('bold')
            box.label.set_color('#d0d5db')
            box.text_disp.set_fontsize(17.0 * self.font_scale)
            box.text_disp.set_color('#f2f4f6')
            for spine in box.ax.spines.values():
                spine.set_color('#444c56')
                spine.set_linewidth(1.0)

        self.btn_start.on_clicked(self.start)
        self.btn_pause.on_clicked(self.pause)
        self.btn_reset.on_clicked(self.reset)
        self.btn_view.on_clicked(self.reset_view)
        self.btn_save.on_clicked(self.save)
        self.btn_apply.on_clicked(self.apply_targets)

    def start(self, _event):
        snap = self.node.snapshot()
        if snap.start is None:
            self.status_message = '等待下一帧 odometry 锁定起点…'
        else:
            self.status_message = '正在采集。'
        self.node.set_collecting(True)

    def pause(self, _event):
        self.node.set_collecting(False)
        self.status_message = '采集已暂停；ROS 状态仍继续监控。'

    def reset(self, _event):
        self.node.set_collecting(False)
        self.node.reset_test()
        self.status_message = '轨迹已清空；点击“开始采集”开始新测试。'
        self.last_saved = '未保存'

    def reset_view(self, _event):
        self.ax_xyz.view_init(elev=24, azim=-58)
        try:
            self.ax_xyz.set_box_aspect((1.25, 1.0, 0.65))
        except Exception:
            pass
        self.status_message = '三维视角已重置；鼠标拖动可继续自由旋转。'
        self.fig.canvas.draw_idle()

    def save(self, _event):
        path = self.node.export_csv(self.output_dir)
        if path is None:
            self.status_message = '暂无可保存数据。'
        else:
            self.last_saved = path
            self.status_message = f'CSV 已保存：{path}'
            print(f'[UI] CSV 已保存: {path}')

    @staticmethod
    def _parse_optional_float(text: str) -> Optional[float]:
        text = text.strip()
        if not text:
            return None
        value = float(text)
        if not math.isfinite(value):
            raise ValueError('not finite')
        return value

    def apply_targets(self, _event):
        try:
            dist = self._parse_optional_float(self.box_distance.text)
            angle = self._parse_optional_float(self.box_angle.text)
        except ValueError:
            self.status_message = '真值输入无效：请输入数字，或留空。'
            return
        self.node.set_targets(dist, angle)
        self.status_message = f'真值已应用：距离={dist} m，角度={angle}°'

    def _local_series(self, snap: Snapshot):
        if not snap.samples or snap.start is None:
            return [], [], [], [], [], [], []
        start = snap.start
        c = math.cos(start.yaw)
        sn = math.sin(start.yaw)
        xs, ys, zs, ts, speeds, cmd_speeds, yaws = [], [], [], [], [], [], []
        acc_yaw = 0.0
        prev_yaw = start.yaw
        for s in snap.samples:
            dx = s.x - start.x
            dy = s.y - start.y
            xs.append(c * dx + sn * dy)
            ys.append(-sn * dx + c * dy)
            zs.append(s.z - start.z)
            ts.append(max(0.0, s.stamp - start.stamp))
            speeds.append(math.hypot(s.vx, s.vy))
            cmd_speeds.append(math.hypot(s.cmd_vx, s.cmd_vy))
            acc_yaw += wrap_to_pi(s.yaw - prev_yaw)
            prev_yaw = s.yaw
            yaws.append(math.degrees(acc_yaw))
        return xs, ys, zs, ts, speeds, cmd_speeds, yaws

    @staticmethod
    def _trim_relevant(items: List[str], keywords: Tuple[str, ...], limit: int) -> List[str]:
        preferred = [x for x in items if any(k in x.lower() for k in keywords)]
        rest = [x for x in items if x not in preferred]
        return (preferred + rest)[:limit]

    @staticmethod
    def _shorten(text: str, max_len: int = 46) -> str:
        if len(text) <= max_len:
            return text
        return '…' + text[-(max_len - 1):]

    def _set_card(self, idx: int, value: str, ok: Optional[bool] = None,
                  smaller: bool = False, color: Optional[str] = None):
        self.card_values[idx].set_text(value)
        self.card_values[idx].set_fontsize((23 if smaller else 29) * self.font_scale)
        if color is not None:
            # 分级配色（绿/黄/红）优先于 ok 的二分配色
            self.card_values[idx].set_color(color)
        elif ok is True:
            self.card_values[idx].set_color('#7CFC8A')
        elif ok is False:
            self.card_values[idx].set_color('#FF7373')
        else:
            self.card_values[idx].set_color('white')

    def update(self, _frame):
        snap = self.node.snapshot()
        xs, ys, zs, ts, speeds, cmd_speeds, yaws = self._local_series(snap)

        age_text = f'{snap.odom_age * 1000.0:.0f} ms' if math.isfinite(snap.odom_age) else '--'
        forward = lateral = displacement = 0.0
        speed = cmd_speed = 0.0
        yaw_deg = math.degrees(snap.total_yaw)
        if xs:
            forward, lateral = xs[-1], ys[-1]
            displacement = math.hypot(forward, lateral)
            speed, cmd_speed = speeds[-1], cmd_speeds[-1]

        # ---- 自动开始 ----
        # 启动后 AUTO_START_DELAY_S 秒内没有任何按键，就自动归零并开始采集，
        # 免得人站那儿干等。按键走过同一条 _begin_fresh 路径。
        if not self._auto_started and (time.monotonic() - self._t_launch) >= AUTO_START_DELAY_S:
            self._auto_started = True
            if not snap.collecting:
                self._begin_fresh(
                    f'启动后 {AUTO_START_DELAY_S:.0f} 秒无操作，已自动归零并开始采集。')

        dist_err_text = '--'
        dist_err_card = '--'
        dist_err_color = None
        if snap.target_distance is not None:
            err = forward - snap.target_distance
            pct = (err / snap.target_distance * 100.0) if abs(snap.target_distance) > 1e-9 else float('nan')
            dist_err_text = f'{err:+.4f} m' + (f' ({pct:+.2f}%)' if math.isfinite(pct) else '')
            dist_err_card = f'{err:+.3f} m\n{pct:+.2f}%' if math.isfinite(pct) else f'{err:+.3f} m'
            if math.isfinite(pct):
                dist_err_color = grade_color(
                    abs(pct), DIST_ERR_GOOD_PCT, DIST_ERR_FAIR_PCT)

        # ---- 角度：方向感知 + 误差当主数字 ----
        #
        # 以前卡片第一行是"已转角度"（358°），误差缩在第二行小字里，
        # 一眼看不出到底差在哪。现在第一行直接是**误差**（-2.0°），
        # 第二行才是"已转多少 + 转向"，并按阈值染色。
        angle_err_text = '--'
        angle_err_value = None
        direction = rotation_direction(yaw_deg)
        if snap.target_angle_deg is not None:
            err = signed_angle_error(yaw_deg, snap.target_angle_deg)
            angle_err_value = err
            denom = abs(snap.target_angle_deg)
            pct = (err / denom * 100.0) if denom > 1e-9 else float('nan')
            angle_err_text = f'{err:+.2f}°' + (
                f' ({pct:+.2f}%)' if math.isfinite(pct) else '')
            angle_err_card = f'{err:+.1f}°\n已转 {yaw_deg:+.1f}° {direction}'
            angle_err_color = grade_color(
                abs(err), ANGLE_ERR_GOOD_DEG, ANGLE_ERR_FAIR_DEG)
        else:
            # 没填真值时不编造"误差"，老实显示转角和方向
            angle_err_card = f'{yaw_deg:+.1f}°\n{direction}'
            angle_err_color = None

        # Big metric cards.
        odom_value = f'{snap.odom_hz:.1f} Hz\n{age_text}' if snap.odom_connected else '未连接'
        self._set_card(0, odom_value, snap.odom_connected, smaller=True)
        self._set_card(1, f'{forward:+.3f} m')
        self._set_card(2, f'{lateral:+.3f} m')
        self._set_card(3, f'{speed:.2f} / {cmd_speed:.2f}\nm/s', smaller=True)
        self._set_card(4, dist_err_card, None, smaller=True, color=dist_err_color)
        self._set_card(5, angle_err_card, None, smaller=True, color=angle_err_color)

        # Interactive 3D trajectory.  Matplotlib's 3D axes retain the user's
        # camera rotation while data and limits update.
        self.xyz_line.set_data(xs, ys)
        self.xyz_line.set_3d_properties(zs)
        if xs:
            self.xyz_current.set_data([xs[-1]], [ys[-1]])
            self.xyz_current.set_3d_properties([zs[-1]])
            heading = math.radians(yaw_deg)
            arrow_len = max(0.15, min(0.55, 0.12 + 0.10 * max(displacement, 1.0)))
            hx = [xs[-1], xs[-1] + arrow_len * math.cos(heading)]
            hy = [ys[-1], ys[-1] + arrow_len * math.sin(heading)]
            hz = [zs[-1], zs[-1]]
            self.heading_line.set_data(hx, hy)
            self.heading_line.set_3d_properties(hz)

            xmin, xmax = min(xs), max(xs)
            ymin, ymax = min(ys), max(ys)
            zmin, zmax = min(zs), max(zs)
            xr = max(xmax - xmin, 0.30)
            yr = max(ymax - ymin, 0.30)
            zr = max(zmax - zmin, 0.18)
            pad_xy = 0.16 * max(xr, yr)
            pad_z = 0.22 * zr
            self.ax_xyz.set_xlim(xmin - pad_xy, xmax + pad_xy)
            self.ax_xyz.set_ylim(ymin - pad_xy, ymax + pad_xy)
            self.ax_xyz.set_zlim(zmin - pad_z, zmax + pad_z)
        else:
            self.xyz_current.set_data([], [])
            self.xyz_current.set_3d_properties([])
            self.heading_line.set_data([], [])
            self.heading_line.set_3d_properties([])
            self.ax_xyz.set_xlim(-0.5, 0.5)
            self.ax_xyz.set_ylim(-0.5, 0.5)
            self.ax_xyz.set_zlim(-0.25, 0.25)

        self.speed_meas.set_data(ts, speeds)
        self.speed_cmd.set_data(ts, cmd_speeds)
        self.ax_speed.relim(); self.ax_speed.autoscale_view()
        if not ts:
            self.ax_speed.set_xlim(0.0, 5.0)
            self.ax_speed.set_ylim(-0.05, 0.5)

        self.yaw_line.set_data(ts, yaws)
        self.ax_yaw.relim(); self.ax_yaw.autoscale_view()
        if not ts:
            self.ax_yaw.set_xlim(0.0, 5.0)
            self.ax_yaw.set_ylim(-10.0, 10.0)

        mode = '采集中' if snap.collecting else '暂停'
        odom_state = '已连接' if snap.odom_connected else '未连接'
        cmd_state = '已连接' if snap.cmd_connected else '未连接'
        odom_bits = [f'{snap.odom_hz:.1f} Hz', age_text]
        self.status_text.set_text(
            f'里程计 {self.node.odom_topic}  {odom_state}  '
            f'{" / ".join(odom_bits)}     指令 {cmd_state}     模式 {mode}\n'
            f'{self.status_message}\n'
            f'[空格] 开始/暂停    [R] 归零    [P] 暂停    '
            f'启动 {AUTO_START_DELAY_S:.0f} 秒内无操作会自动开始'
        )

        # 标题带误差，抬头就能看到，不用眯着眼找小字。
        if snap.target_distance is not None or snap.target_angle_deg is not None:
            self.fig.suptitle(
                f'{UI_TITLE}     距离误差 {dist_err_text}     角度误差 {angle_err_text}',
                fontsize=20 * self.font_scale, fontweight='bold', y=0.985,
            )
        else:
            self.fig.suptitle(UI_TITLE,
                              fontsize=22 * self.font_scale,
                              fontweight='bold', y=0.985)

        return (
            *self.card_values, self.status_text,
            self.xyz_line, self.xyz_current, self.heading_line,
            self.speed_meas, self.speed_cmd, self.yaw_line,
        )

    def on_close(self, _event):
        self.node.set_collecting(False)

    def on_key(self, event):
        """键盘快捷键。

        [空格] / [回车]  未采集 -> 归零并开始；采集中 -> 暂停
        [r]              归零，重新准备下一趟
        [p]              暂停
        """
        key = (event.key or '').lower()
        if key in (' ', 'enter', 'space'):
            if self.node.snapshot().collecting:
                self.pause(None)
            else:
                self._begin_fresh('键盘开始：已归零并开始采集。')
        elif key == 'r':
            self.reset(None)
        elif key == 'p':
            self.pause(None)

    def _begin_fresh(self, message: str) -> None:
        """归零 + 开始采集。自动开始和按键开始走同一条路径。"""
        self.reset(None)
        self.start(None)
        self.status_message = message

    def run(self):
        if getattr(self, 'maximize', False):
            maximize_figure_window(self.fig)
        plt.show()

def parse_args(argv=None):
    import sys
    if argv is None:
        argv = sys.argv[1:]
    argv = list(argv)
    # Also tolerate the common `ros2 run ... -- --topic ...` spelling.
    if argv and argv[0] == '--':
        argv = argv[1:]
    parser = argparse.ArgumentParser(description='ROS 2 odometry live dashboard with Matplotlib.')
    parser.add_argument('--topic', default='/odometry', help='nav_msgs/msg/Odometry topic')
    parser.add_argument('--cmd-topic', default='/cmd_vel_controller', help='geometry_msgs/msg/Twist command topic')
    parser.add_argument('--max-points', type=int, default=6000, help='maximum samples retained in UI')
    parser.add_argument('--ui-hz', type=float, default=10.0, help='UI refresh rate, 2..30 Hz')
    parser.add_argument('--namespace-filter', default='', help='reserved graph filter string')
    parser.add_argument('--output-dir', default='~/odom_accuracy_logs', help='CSV output directory')
    parser.add_argument('--font-scale', type=float, default=1.0, help='UI scale; v0.4 already uses large default text, e.g. 1.15 for extra large')
    parser.add_argument('--no-maximize', action='store_true', help='do not maximize the dashboard window')
    args, ros_args = parser.parse_known_args(argv)
    return args, ros_args


def main(args=None):
    parsed, ros_args = parse_args(args)
    rclpy.init(args=ros_args)
    node = OdomDashboardNode(
        odom_topic=parsed.topic,
        cmd_topic=parsed.cmd_topic,
        max_points=parsed.max_points,
        namespace_filter=parsed.namespace_filter,
    )

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        ui = DashboardUI(
            node=node,
            output_dir=parsed.output_dir,
            ui_hz=parsed.ui_hz,
            font_scale=parsed.font_scale,
            maximize=not parsed.no_maximize,
        )
        ui.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.set_collecting(False)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
