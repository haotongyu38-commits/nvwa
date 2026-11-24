#!/usr/bin/env python3
"""logo 目标量 / PID 建议的**纯逻辑层**（不 import rclpy，可在无 ROS 环境下单测）。

为什么单独拆一层
----------------
改造前 `logo_target_pub.py` 把 JSON 解析、帧配对、PID 和消息发布全塞在回调里，
导致三类缺陷无法被发现也无法被测试：

1. **JSON 结构读错**：`/logo_pnp/results` 的实际结构是
   `{"stamp_sec":…, "stamp_nanosec":…, "result": {"detections": [...]}}`，
   而旧代码读顶层的 `data.get('detections')`，永远拿到空列表 —— 于是
   `center_u` 永远是 None，横向控制永远不工作，且**没有任何报错**。
2. **同帧配对缺失**：位姿（PoseStamped）和检测（JSON）各自刷新各自的
   `last_update`，两个不同帧的数据会被拼在一起用。
3. **NaN 进 Twist**：横向不可观测时 `angular.z = NaN` 却仍然 `valid = True`，
   把"我不知道"伪装成一条速度指令丢给底盘。

本模块把这三件事变成可测的纯函数：输入是两个观测 + 时间，输出是一份
**每个字段都有限**的控制决策 + 明确原因码。
"""

from dataclasses import dataclass
import json
import math
from typing import Optional

# ---- 原因码：invalid 时必须给出具体原因，禁止空串 ----
REASON_OK = 'OK'
REASON_NO_RESULTS = 'NO_RESULTS'
REASON_NO_POSE = 'NO_POSE'
REASON_FRAME_MISMATCH = 'FRAME_MISMATCH'
REASON_STALE = 'STALE'
REASON_FUTURE_STAMP = 'FUTURE_STAMP'
REASON_NO_DETECTION = 'NO_DETECTION'
REASON_DETECTION_INVALID = 'DETECTION_INVALID'
REASON_KEYPOINTS_MISSING = 'KEYPOINTS_MISSING'
REASON_POSE_NOT_FORWARD = 'POSE_NOT_FORWARD'
REASON_BAD_RESULTS_JSON = 'BAD_RESULTS_JSON'
REASON_PID_NONFINITE = 'PID_NONFINITE'

# 节点声明的**全部**参数。放在这里是为了让 test 能把 yaml 的键与它比对：
# 改造前 logo_ros_params.yaml 写的是 kp_distance/ki_distance/kp_pixel/ki_pixel，
# 而节点声明的是 kp_long/ki_long/kp_lat/ki_lat —— ROS 2 对未声明的覆盖参数
# 不报错、直接忽略，于是 PID 一直用默认值，调参等于没调。
PARAMETER_DEFAULTS = {
    'pose_topic': '/nuwa/logo/pose',
    'results_topic': '/logo_pnp/results',
    'target_topic': '/nuwa/logo/target',
    'valid_topic': '/nuwa/logo/valid',
    'cmd_topic': '/nuwa/br/cmd_vel_logo',
    'reason_topic': '/nuwa/logo/cmd_reason',
    'max_age_s': 0.20,
    'target_distance_m': 0.60,
    # <=0 表示"用标定文件的主点"，不再内置 640x480 时代的 301.13
    'image_cx_px': 0.0,
    'camera_calibration': '',
    'kp_long': 1.2, 'ki_long': 0.4, 'kd_long': 0.05, 'max_linear_mps': 0.35,
    'kp_lat': 2.0, 'ki_lat': 0.1, 'kd_lat': 0.02, 'max_angular_rps': 0.8,
    'allow_longitudinal_without_lateral': False,
}

MODE_FULL = 'FULL'
MODE_STOP = 'STOP'

# 时钟允许的"未来"容差：仿真/时钟跳变时个别帧的 stamp 会略超前，
# 超过这个量就必须当异常处理，不能拿未来帧做控制。
_FUTURE_TOLERANCE_S = 0.5


@dataclass(frozen=True)
class FrameStamp:
    """一帧的采集时刻（ROS header.stamp 的 sec/nanosec 原样保留，不降精度）。"""

    sec: int
    nanosec: int

    def key(self):
        return (self.sec, self.nanosec)

    def seconds(self) -> float:
        return float(self.sec) + float(self.nanosec) * 1e-9


@dataclass(frozen=True)
class ResultsObservation:
    """一帧检测结果。center_u 为 None 表示"这一帧没有可用的横向量"。"""

    stamp: FrameStamp
    center_u: Optional[float]
    reason: str


@dataclass(frozen=True)
class PoseObservation:
    """一帧位姿（相机光学系下的平移）。"""

    stamp: FrameStamp
    x_m: float
    y_m: float
    z_m: float


@dataclass(frozen=True)
class ControlDecision:
    """控制决策。**任何分支下 v_long / w_lat 都是有限值**。"""

    valid: bool
    mode: str
    reason: str
    v_long: float
    w_lat: float
    center_u: Optional[float]
    distance_m: Optional[float]
    dx_m: float
    dy_m: float
    range_m: float
    e_long_m: float
    e_px: float


def _stamp_of(data) -> Optional[FrameStamp]:
    if not isinstance(data, dict):
        return None
    sec = data.get('stamp_sec')
    nanosec = data.get('stamp_nanosec')
    if not isinstance(sec, int) or not isinstance(nanosec, int):
        return None
    if nanosec < 0 or nanosec >= 1000000000:
        return None
    return FrameStamp(sec, nanosec)


def _center_u_of(det) -> Optional[float]:
    """优先用 9 个关键点的 u 均值，退化到 bbox 中心。

    形心比 bbox 中心抗遮挡（bbox 会被外扩的 ROI/边框带偏），但两者都要求
    **至少有一个能用的数**；都没有就返回 None，绝不填 0。
    """
    keypoints = det.get('keypoints')
    if isinstance(keypoints, list):
        us = [
            float(kp['u_px'])
            for kp in keypoints
            if isinstance(kp, dict) and kp.get('u_px') is not None
            and float(kp.get('confidence', 1.0)) >= 0.3
        ]
        us = [u for u in us if math.isfinite(u)]
        if us:
            return sum(us) / len(us)
    bbox = det.get('bbox_xyxy_px')
    if isinstance(bbox, (list, tuple)) and len(bbox) >= 4:
        try:
            x1, x2 = float(bbox[0]), float(bbox[2])
        except (TypeError, ValueError):
            return None
        if math.isfinite(x1) and math.isfinite(x2):
            return 0.5 * (x1 + x2)
    return None


def parse_results_json(text: str) -> Optional[ResultsObservation]:
    """解析 `/logo_pnp/results`。

    只接受**真实发布结构** `{"result": {"detections": [...]}}`。
    结构不符时返回 None（而不是"空检测列表"）：把"读错结构"当成
    "这一帧没目标"正是改造前那个静默失效的根源。
    """
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    stamp = _stamp_of(data)
    if stamp is None:
        return None
    result = data.get('result')
    if not isinstance(result, dict):
        return None
    detections = result.get('detections')
    if not isinstance(detections, list):
        return None
    if not detections:
        return ResultsObservation(stamp, None, REASON_NO_DETECTION)

    det = detections[0]
    if not isinstance(det, dict):
        return None
    # 发布端会带 valid 字段；显式 false 才是"检测到了但位姿无效"。
    if det.get('valid') is False:
        return ResultsObservation(stamp, None, REASON_DETECTION_INVALID)

    center_u = _center_u_of(det)
    if center_u is None:
        return ResultsObservation(stamp, None, REASON_KEYPOINTS_MISSING)
    return ResultsObservation(stamp, center_u, REASON_OK)


def make_pose(stamp: FrameStamp, x_m: float, y_m: float, z_m: float) -> PoseObservation:
    return PoseObservation(stamp, float(x_m), float(y_m), float(z_m))


class FramePairer:
    """只配对**同一帧**的检测与位姿。

    位姿和检测是两条独立话题，谁先到都可能；旧实现各自 `touch()`，
    于是"上一帧的位姿 + 这一帧的检测"会被当成同一帧用。这里按
    `header.stamp`（sec+nanosec 全精度）严格配对，不同帧一律不采用。
    """

    def __init__(self) -> None:
        self._results: Optional[ResultsObservation] = None
        self._pose: Optional[PoseObservation] = None

    def set_results(self, observation: Optional[ResultsObservation]) -> None:
        self._results = observation

    def set_pose(self, observation: Optional[PoseObservation]) -> None:
        self._pose = observation

    def clear(self) -> None:
        self._results = None
        self._pose = None

    @property
    def results(self) -> Optional[ResultsObservation]:
        return self._results

    @property
    def pose(self) -> Optional[PoseObservation]:
        return self._pose

    def decide(
        self,
        now_s: float,
        max_age_s: float,
        target_distance_m: float,
        cx_px: float,
        pid_long,
        pid_lat,
        dt: float,
        allow_longitudinal_without_lateral: bool = False,
    ) -> ControlDecision:
        """给出这一拍的控制决策。

        任何停走分支都会 `reset()` 两路 PID：绝不让积分项带着上一帧的误差继续跑。
        """

        def stop(reason: str, center_u=None, distance_m=None) -> ControlDecision:
            pid_long.reset()
            pid_lat.reset()
            return ControlDecision(
                valid=False,
                mode=MODE_STOP,
                reason=reason,
                v_long=0.0,
                w_lat=0.0,
                center_u=center_u,
                distance_m=distance_m,
                dx_m=math.nan,
                dy_m=math.nan,
                range_m=math.nan,
                e_long_m=math.nan,
                e_px=math.nan,
            )

        if self._results is None:
            return stop(REASON_NO_RESULTS)
        if self._pose is None:
            return stop(REASON_NO_POSE, center_u=self._results.center_u)

        results, pose = self._results, self._pose
        if results.stamp.key() != pose.stamp.key():
            # 两个话题不是同一帧 -> 任何一个组合出来的距离/横向都是拼凑的
            return stop(REASON_FRAME_MISMATCH, center_u=results.center_u)

        age_s = now_s - results.stamp.seconds()
        if age_s < -_FUTURE_TOLERANCE_S:
            return stop(REASON_FUTURE_STAMP, center_u=results.center_u)
        if age_s > max_age_s:
            return stop(REASON_STALE, center_u=results.center_u)

        if not math.isfinite(pose.z_m) or pose.z_m <= 0.0:
            return stop(REASON_POSE_NOT_FORWARD, center_u=results.center_u)
        if results.center_u is None:
            if results.reason == REASON_DETECTION_INVALID:
                return stop(REASON_DETECTION_INVALID)
            if not allow_longitudinal_without_lateral:
                return stop(results.reason if results.reason != REASON_OK else
                            REASON_KEYPOINTS_MISSING)
        if results.center_u is not None and not math.isfinite(results.center_u):
            return stop(REASON_KEYPOINTS_MISSING)

        distance_m = pose.z_m
        dx, dy = pose.x_m, pose.y_m
        if not (math.isfinite(dx) and math.isfinite(dy)):
            return stop(REASON_POSE_NOT_FORWARD, center_u=results.center_u,
                        distance_m=distance_m)

        e_long = distance_m - target_distance_m
        v_long = pid_long.step(e_long, dt)

        if results.center_u is None:
            # 显式允许"只能纵向"时才走到这里；横向给有限的 0，不用 NaN 暗示下游。
            pid_lat.reset()
            w_lat = 0.0
            e_px = math.nan
        else:
            e_px = (results.center_u - cx_px) / max(cx_px, 1.0)
            w_lat = -pid_lat.step(e_px, dt)

        if not math.isfinite(v_long) or not math.isfinite(w_lat):
            # PID 拿到非法输入（dt<=0、误差非有限）时输出 NaN：
            # 这时必须停车并说明，而不是把 NaN 发出去。
            return stop(REASON_PID_NONFINITE, center_u=results.center_u,
                        distance_m=distance_m)

        rng = math.sqrt(dx * dx + dy * dy + distance_m * distance_m)
        return ControlDecision(
            valid=True,
            mode=MODE_FULL,
            reason=REASON_OK,
            v_long=float(v_long),
            w_lat=float(w_lat),
            center_u=results.center_u,
            distance_m=distance_m,
            dx_m=dx,
            dy_m=dy,
            range_m=rng,
            e_long_m=e_long,
            e_px=e_px,
        )
