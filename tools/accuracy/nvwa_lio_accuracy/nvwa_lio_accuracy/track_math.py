"""纯数学部分：不 import ROS，方便离线单测。

精度测试要能被人复核，所以所有判据都在这里算，节点只负责取数据和打印。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


def wrap_pi(angle: float) -> float:
    """把角度折算到 (-pi, pi]。"""
    if not math.isfinite(angle):
        return float("nan")
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """四元数取平面航向角（绕 z）。

    用 atan2 而不是 asin 形式，避免 |z| 接近 1 时数值不稳。
    """
    values = (x, y, z, w)
    if not all(math.isfinite(v) for v in values):
        return float("nan")
    norm = math.sqrt(sum(v * v for v in values))
    if norm < 1e-9:
        # 零四元数不是合法姿态。返回 NaN 让上层拒绝，而不是当成 0 度。
        return float("nan")
    x, y, z, w = (v / norm for v in values)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


@dataclass
class Sample:
    t: float
    x: float
    y: float
    yaw: float


@dataclass
class Track:
    """一段轨迹的累积统计。

    采样按到达顺序累积，路径长度是**逐步累加**的（不是首尾直线距离）——
    差别正是"推歪了"与"推直了"的区分依据。
    """

    samples: list[Sample] = field(default_factory=list)
    path_length: float = 0.0
    yaw_total: float = 0.0
    _last_raw_yaw: float | None = None

    def reset(self) -> None:
        self.samples.clear()
        self.path_length = 0.0
        self.yaw_total = 0.0
        self._last_raw_yaw = None

    def add(self, t: float, x: float, y: float, yaw: float) -> bool:
        """加入一个采样；坐标或角度非法时返回 False 且不污染统计。"""
        if not (math.isfinite(t) and math.isfinite(x) and math.isfinite(y)
                and math.isfinite(yaw)):
            return False

        if self.samples:
            previous = self.samples[-1]
            self.path_length += math.hypot(x - previous.x, y - previous.y)

        # 航向必须**解卷绕**累加：原地转 360° 时原始 yaw 会在 ±pi 处跳变，
        # 直接取末值只能得到 0° 附近的数，看起来像"完全没转"。
        if self._last_raw_yaw is None:
            self.yaw_total = 0.0
        else:
            self.yaw_total += wrap_pi(yaw - self._last_raw_yaw)
        self._last_raw_yaw = yaw

        self.samples.append(Sample(t=t, x=x, y=y, yaw=yaw))
        return True

    # ---- 派生量 ----

    @property
    def count(self) -> int:
        return len(self.samples)

    @property
    def duration(self) -> float:
        if self.count < 2:
            return 0.0
        return self.samples[-1].t - self.samples[0].t

    @property
    def start(self) -> Sample | None:
        return self.samples[0] if self.samples else None

    @property
    def end(self) -> Sample | None:
        return self.samples[-1] if self.samples else None

    def displacement(self) -> tuple[float, float, float]:
        """起点到终点的平面位移 (dx, dy, 模长)。"""
        if self.count < 2:
            return (0.0, 0.0, 0.0)
        first, last = self.samples[0], self.samples[-1]
        dx, dy = last.x - first.x, last.y - first.y
        return (dx, dy, math.hypot(dx, dy))

    def closure_error(self) -> tuple[float, float, float]:
        """闭环误差，语义同 displacement，单独命名便于阅读结果。"""
        return self.displacement()

    def max_lateral_deviation(self) -> float:
        """相对"起点→终点"连线的最大横向偏离。

        直线测试里用来判断"是真推直了，还是路径长度靠左右摆动凑出来的"。
        首尾重合（闭环测试）时这条线退化，返回 NaN 而不是 0。
        """
        dx, dy, norm = self.displacement()
        if self.count < 3 or norm < 1e-6:
            return float("nan")
        ux, uy = dx / norm, dy / norm
        origin = self.samples[0]
        return max(
            abs(-uy * (s.x - origin.x) + ux * (s.y - origin.y))
            for s in self.samples)

    def initial_speed(self, window_s: float = 0.5) -> float:
        """记录刚开始时的速度。用来发现"还没按开始车就已经在动"。

        这种情况下测出的位移从"按开始的那一刻"算起，会比真实走的路程短，
        必须提醒用户，否则误差会莫名其妙偏大。
        """
        if self.count < 2:
            return 0.0
        t0 = self.samples[0].t
        best = 0.0
        for previous, current in zip(self.samples, self.samples[1:]):
            if current.t - t0 > window_s:
                break
            dt = current.t - previous.t
            if dt <= 1e-6:
                continue
            best = max(best, math.hypot(current.x - previous.x,
                                        current.y - previous.y) / dt)
        return best

    def initial_angular_rps(self, window_s: float = 0.5) -> float:
        """记录刚开始时的角速度。

        旋转测试里平移恒为 0，只看线速度会漏掉"开始前已经在转"这种情况。
        """
        if self.count < 2:
            return 0.0
        t0 = self.samples[0].t
        best = 0.0
        for previous, current in zip(self.samples, self.samples[1:]):
            if current.t - t0 > window_s:
                break
            dt = current.t - previous.t
            if dt <= 1e-6:
                continue
            best = max(best, abs(wrap_pi(current.yaw - previous.yaw)) / dt)
        return best

    def max_speed(self) -> float:
        if self.count < 2:
            return 0.0
        best = 0.0
        for previous, current in zip(self.samples, self.samples[1:]):
            dt = current.t - previous.t
            if dt <= 1e-6:
                continue
            step = math.hypot(current.x - previous.x, current.y - previous.y)
            best = max(best, step / dt)
        return best


def is_still(
    track: Track,
    *,
    eps_linear_mps: float,
    eps_angular_rps: float,
    window_s: float,
) -> bool:
    """最近 `window_s` 秒是否基本没动（判定自动停止用）。

    同时看线速度和角速度：四舵轮能纯横移、也能原地转，只看线速度会把
    原地旋转误判成静止。
    """
    if track.count < 2 or window_s <= 0.0:
        return False
    t_end = track.samples[-1].t
    tail = [s for s in track.samples if t_end - s.t <= window_s]
    if len(tail) < 2:
        return False

    moved = 0.0
    turned = 0.0
    for previous, current in zip(tail, tail[1:]):
        dt = current.t - previous.t
        if dt <= 1e-6:
            continue
        moved = max(moved, math.hypot(current.x - previous.x,
                                      current.y - previous.y) / dt)
        turned = max(turned, abs(wrap_pi(current.yaw - previous.yaw)) / dt)
    return moved <= eps_linear_mps and turned <= eps_angular_rps


def signed_yaw_error(measured_deg: float, truth_deg: float) -> float:
    """方向感知的航向误差。

    真值通常按"绝对值"填（例如转一圈就填 360）。但实际可能顺时针也可能
    逆时针转，直接 `measured - truth` 在逆时针时会算出
    `-358 - 360 = -718°` 这种垃圾数字。

    规则：按实测转向决定真值的符号，再作差。

        实测 +358°（顺时针），真值 360 -> -2.0°（少转 2 度）
        实测 -358°（逆时针），真值 360 -> +2.0°（少转 2 度，方向相反）
    """
    if abs(truth_deg) < 1e-9:
        return measured_deg
    if abs(measured_deg) < 1e-9:
        return -abs(truth_deg)
    return measured_deg - math.copysign(abs(truth_deg), measured_deg)


def format_report(track: Track, method: str, *, truth_length_m: float = 0.0,
                  truth_yaw_deg: float = 0.0) -> list[str]:
    """结果文本。真值缺失时如实写"未提供"，绝不用自身结果伪造误差。"""
    lines: list[str] = []
    dx, dy, magnitude = track.displacement()

    if method == "linear":
        lines.append(f"真值（卷尺）        : {truth_length_m:.3f} m")
        lines.append(f"里程计路径长度      : {track.path_length:.3f} m")
        lines.append(f"里程计端点位移      : {magnitude:.3f} m")
        lines.append(f"  起点 → 终点 dx,dy : {dx:+.3f} m, {dy:+.3f} m")
        lateral = track.max_lateral_deviation()
        lines.append(
            f"最大横向偏离        : {lateral:.3f} m"
            if math.isfinite(lateral) else
            "最大横向偏离        : N/A（样本不足或首尾过近）")
        if truth_length_m > 0.0:
            error = magnitude - truth_length_m
            lines.append(f"端点误差            : {error:+.3f} m "
                         f"({100.0 * error / truth_length_m:+.2f} %)")
            ratio = magnitude / truth_length_m
            lines.append(f"尺度比 (里程/真值)  : {ratio:.4f}")
        else:
            lines.append("端点误差            : N/A（未提供真值）")
    elif method == "loop":
        lines.append("真值                : 回到起点 (0, 0)")
        lines.append(f"闭环误差            : {magnitude:.3f} m")
        lines.append(f"  dx / dy           : {dx:+.3f} m / {dy:+.3f} m")
        lines.append(f"  航向残差          : "
                     f"{math.degrees(wrap_pi(track.yaw_total)):+.2f}°")
        lines.append(f"总路径长度          : {track.path_length:.3f} m")
        if track.path_length > 1e-6:
            lines.append(f"闭环误差率          : "
                         f"{100.0 * magnitude / track.path_length:.2f} % "
                         "(误差 / 总路程)")
    elif method == "rotation":
        turned = math.degrees(track.yaw_total)
        direction = ("顺时针" if turned > 0.05
                     else "逆时针" if turned < -0.05 else "未转动")
        lines.append(f"真值                : {truth_yaw_deg:.1f}°")
        lines.append(f"里程计累计航向      : {turned:+.2f}°  ({direction})")
        if abs(truth_yaw_deg) > 1e-9:
            # 方向感知：逆时针转一圈不能算成 -718°
            error = signed_yaw_error(turned, truth_yaw_deg)
            lines.append(f"航向误差            : {error:+.2f}°")
            lines.append(f"漂移率              : "
                         f"{100.0 * error / abs(truth_yaw_deg):+.2f} %")
            # 折算成"每圈误差"，多圈测试时看这个更直观
            turns = abs(truth_yaw_deg) / 360.0
            if turns > 1e-9:
                lines.append(f"每 360° 折算误差    : {error / turns:+.2f}°")
            # 误差/实测转角，用来判断是不是比例漂移
            if abs(turned) > 1e-9:
                lines.append(f"相对转角误差率      : "
                             f"{100.0 * error / abs(turned):+.2f} %")
        else:
            lines.append("航向误差            : N/A（未提供真值）")
    else:
        raise ValueError(f"未知测试方法: {method}")

    lines.append(f"样本数              : {track.count}")
    lines.append(f"时长                : {track.duration:.2f} s")
    if track.duration > 1e-6:
        lines.append(f"最大速度            : {track.max_speed():.3f} m/s")
    return lines
