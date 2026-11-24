#!/usr/bin/env python3
"""logo_pnp -> 下位机目标量 + PID 速度建议。

发布三样东西（**全是建议值，不是最终命令**）：

1. `/nuwa/logo/target`  Vector3Stamped
   x = dx (米, 横向)   y = dy (米, 纵向)   z = distance (米, 光轴前后)
2. `/nuwa/logo/valid`   Bool           false = 本帧没有可用目标
3. `/nuwa/logo/cmd_proposal` Twist     由 PID 算出的速度建议
   linear.x  = 前后：距离环 PID(distance - target_distance)
   angular.z = 左右：像素差环 PID((cx - u_center) 归一化)

为什么叫 proposal 而不是 cmd_vel：
  仓库里速度只有**一个仲裁器**能下发。这里只是"视觉希望怎么走"，
  必须经过仲裁器（速度上限、优先级、急停）才能到电机。
  直接发 cmd_vel 就是绕过仲裁器 —— 急停时会失效。

PID 的状态机（不沿用旧值）：
  - 目标无效 / 超过 max_age_s 未更新 -> 两路 PID 立刻 reset，Twist 输出**有限的 0**，valid=false
  - 绝不使用上一帧的误差继续积分：那会让机器人追一个已经不存在的目标

安全约定（2026-11 审查修正）
-------------------------------
1. **Twist 里永远不出现 NaN**：改造前横向不可观测时会发 `valid=True` + `angular.z=NaN`，
   把"不知道"伪装成速度指令丢给底盘。现在任何不可用分支都发有限零速度 + 原因码。
2. **检测与位姿必须同帧**：两者按 header.stamp（sec+nanosec）严格配对，
   不同帧一律不采用（旧实现两边各自刷新 last_update，会把不同帧拼在一起）。
3. **JSON 结构必须对上**：`/logo_pnp/results` 的真实结构是
   `{"stamp_sec":…, "result": {"detections": [...]}}`。旧实现读顶层 `detections`，
   在真实结构下永远读到空列表 -> 横向控制永远不工作且无任何报错。现在结构不符会报错。
4. 纯逻辑在 `logo_control_logic.py`（无 ROS 依赖），由 `test_logo_control_logic.py` 单测。
"""
import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Vector3Stamped
from rclpy.node import Node
from std_msgs.msg import Bool, String

from camera_calibration import (
    CalibrationError,
    default_calibration_path,
    load_calibration,
    resolve_cx_px,
)
from logo_control_logic import (
    PARAMETER_DEFAULTS,
    FramePairer,
    FrameStamp,
    make_pose,
    parse_results_json,
)


class Pid:
    """带抗饱和与重置的离散 PID。

    integral 上限用 output_limit / ki 推算，避免积分项把输出顶死。
    """

    def __init__(self, kp: float, ki: float, kd: float, out_limit: float) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_limit = out_limit
        self.reset()

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_error = None

    def step(self, error: float, dt: float) -> float:
        if dt <= 0.0 or not math.isfinite(error):
            return math.nan
        self.integral += error * dt
        if self.ki > 1e-9:
            cap = self.out_limit / self.ki
            self.integral = max(-cap, min(cap, self.integral))
        derivative = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        self.prev_error = error
        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(-self.out_limit, min(self.out_limit, out))


class LogoTargetPub(Node):
    def __init__(self) -> None:
        super().__init__('logo_target_pub')
        # 参数表集中在 logo_control_logic.PARAMETER_DEFAULTS：yaml 里的键必须
        # 与之完全一致，否则 ROS 2 会**静默忽略**（改造前 kp_distance/ki_distance
        # 就是这么失效的，调参等于没调）。test_logo_control_logic 会比对两侧。
        declared = {name: self.declare_parameter(name, default)
                    for name, default in PARAMETER_DEFAULTS.items()}

        def value(name):
            return declared[name].value

        self.pose_topic = value('pose_topic')
        self.results_topic = value('results_topic')
        self.target_topic = value('target_topic')
        self.valid_topic = value('valid_topic')
        # 直接发到仓库既有的 Twist 话题（servo.yaml 里的 topics.twist），
        # 下位机/仲裁器那一侧不用改任何东西就能用。
        self.cmd_topic = value('cmd_topic')
        self.reason_topic = value('reason_topic')
        self.max_age_s = float(value('max_age_s'))

        # ---- 目标距离：比赛中我们想让 logo 停在多远处 ----
        self.target_distance_m = float(value('target_distance_m'))

        # ---- 主点：只认标定文件，不再内置 640x480 时代的 301.13 ----
        calibration_path = value('camera_calibration') or default_calibration_path()
        try:
            self.calibration = load_calibration(calibration_path) if calibration_path else None
            self.cx_px = resolve_cx_px(value('image_cx_px'), self.calibration)
        except CalibrationError as exc:
            raise RuntimeError(f'主点不可用：{exc}') from exc

        # ---- 前后环（距离）----
        self.pid_long = Pid(
            float(value('kp_long')), float(value('ki_long')),
            float(value('kd_long')), float(value('max_linear_mps')))
        # ---- 左右环（像素差），误差用"归一化像素"避免分辨率耦合 ----
        self.pid_lat = Pid(
            float(value('kp_lat')), float(value('ki_lat')),
            float(value('kd_lat')), float(value('max_angular_rps')))

        self.pub_target = self.create_publisher(Vector3Stamped, self.target_topic, 10)
        self.pub_valid = self.create_publisher(Bool, self.valid_topic, 10)
        self.pub_cmd = self.create_publisher(Twist, self.cmd_topic, 10)

        self.create_subscription(PoseStamped, self.pose_topic, self.on_pose, 10)
        self.create_subscription(String, self.results_topic, self.on_results, 10)

        # 整定参数支持**运行中改**，不用重启节点：
        #   ros2 param set /logo_target_pub kp_long 1.5
        # 车在动的时候能直接看响应，这是调 PID 唯一实用的方式。
        self.reload_pid_params()
        self.add_on_set_parameters_callback(self.on_param_change)

        self.pairer = FramePairer()
        self.allow_longitudinal_without_lateral = bool(
            value('allow_longitudinal_without_lateral'))
        self.pub_reason = self.create_publisher(String, self.reason_topic, 10)
        self.last_reason = None
        self.last_time = self.get_clock().now()
        self.create_timer(0.05, self.tick)
        source = self.calibration.source if self.calibration else '（显式配置）'
        self.get_logger().info(
            f'logo_target_pub: target_distance={self.target_distance_m} m, '
            f'cx={self.cx_px:.2f}px 来自 {source}, '
            f'cmd -> {self.cmd_topic}（需经仲裁器，不得直发电机）')

    def reload_pid_params(self, override=None) -> None:
        # 只改增益/限幅，**不清积分**：调参时清积分会让车在运动中突然顿一下
        #
        # override 是本次 set_parameters 里带来的新值。不能在回调里用
        # get_parameter() 读：那时新值还没提交，读到的是旧的 —— 会造成
        # "服务返回成功、参数却纹丝不动"这种最难查的假成功。
        def get(name, default):
            if override is not None and name in override:
                return float(override[name])
            return float(self.get_parameter(name).value)

        self.pid_long.kp = get('kp_long', PARAMETER_DEFAULTS['kp_long'])
        self.pid_long.ki = get('ki_long', PARAMETER_DEFAULTS['ki_long'])
        self.pid_long.kd = get('kd_long', PARAMETER_DEFAULTS['kd_long'])
        self.pid_long.out_limit = get('max_linear_mps', PARAMETER_DEFAULTS['max_linear_mps'])
        self.pid_lat.kp = get('kp_lat', PARAMETER_DEFAULTS['kp_lat'])
        self.pid_lat.ki = get('ki_lat', PARAMETER_DEFAULTS['ki_lat'])
        self.pid_lat.kd = get('kd_lat', PARAMETER_DEFAULTS['kd_lat'])
        self.pid_lat.out_limit = get('max_angular_rps', PARAMETER_DEFAULTS['max_angular_rps'])
        self.target_distance_m = get('target_distance_m', PARAMETER_DEFAULTS['target_distance_m'])
        # 主点 <=0 表示"回到标定值"；没有标定就保持原值，绝不退回内置常数
        configured_cx = get('image_cx_px', 0.0)
        try:
            self.cx_px = resolve_cx_px(configured_cx, self.calibration)
        except CalibrationError:
            self.get_logger().warn('image_cx_px<=0 且无标定文件：保持当前主点不变')

    def on_param_change(self, params):
        from rcl_interfaces.msg import SetParametersResult
        names = {p.name for p in params}
        tunable = {'kp_long', 'ki_long', 'kd_long', 'kp_lat', 'ki_lat', 'kd_lat',
                   'max_linear_mps', 'max_angular_rps', 'target_distance_m',
                   'image_cx_px'}
        if names & tunable:
            override = {p.name: p.value for p in params if p.name in tunable}
            self.reload_pid_params(override)
            self.get_logger().info(
                f'PID 参数已在线更新: long(kp={self.pid_long.kp} ki={self.pid_long.ki} '
                f'kd={self.pid_long.kd}) lat(kp={self.pid_lat.kp} ki={self.pid_lat.ki} '
                f'kd={self.pid_lat.kd}) target={self.target_distance_m}m')
        return SetParametersResult(successful=True)

    # ---- 输入 ----
    def on_pose(self, msg: PoseStamped) -> None:
        stamp = FrameStamp(msg.header.stamp.sec, msg.header.stamp.nanosec)
        t = msg.pose.position
        if not all(math.isfinite(v) for v in (t.x, t.y, t.z)) or t.z <= 0.0:
            # 相机后方的位姿没有任何物理含义：显式作废这一帧，不保留旧值
            self.pairer.set_pose(None)
            return
        self.pairer.set_pose(make_pose(stamp, t.x, t.y, t.z))

    def on_results(self, msg: String) -> None:
        observation = parse_results_json(msg.data)
        if observation is None:
            # 结构不符 = 发布端与订阅端版本不匹配。旧实现把它当成"没有检测"，
            # 于是横向控制静默失效且没有任何报错 —— 必须显式报出来。
            self.get_logger().error(
                'results JSON 结构不符（期望 {"result":{"detections":[...]}}），'
                '本帧作废；检查 logo_pnp 与 logo_target_pub 版本',
                throttle_duration_sec=5.0)
            self.pairer.set_results(None)
            return
        self.pairer.set_results(observation)

    # ---- 输出 ----
    def tick(self) -> None:
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        decision = self.pairer.decide(
            now_s=now.nanoseconds * 1e-9,
            max_age_s=self.max_age_s,
            target_distance_m=self.target_distance_m,
            cx_px=self.cx_px,
            pid_long=self.pid_long,
            pid_lat=self.pid_lat,
            dt=dt,
            allow_longitudinal_without_lateral=self.allow_longitudinal_without_lateral)
        self.publish(decision)

    def publish(self, decision) -> None:
        stamp = self.get_clock().now().to_msg()

        # 1) 目标量：z=距离。无效时用 NaN 表达"未知"（这是测量字段，不是速度命令）
        out = Vector3Stamped()
        out.header.stamp = stamp
        out.vector.x = decision.dx_m
        out.vector.y = decision.dy_m
        out.vector.z = decision.distance_m if decision.distance_m is not None else math.nan
        self.pub_target.publish(out)

        # 2) 有效性
        self.pub_valid.publish(Bool(data=decision.valid))

        # 3) 速度建议：**每个字段都有限**。不可用时发零速度，不用 NaN 暗示下游自判。
        cmd = Twist()
        cmd.linear.x = decision.v_long
        cmd.angular.z = decision.w_lat
        self.pub_cmd.publish(cmd)

        # 4) 原因码：只在变化时发一条，避免刷屏
        if decision.reason != self.last_reason:
            self.last_reason = decision.reason
            reason = String()
            reason.data = decision.reason
            self.pub_reason.publish(reason)

        if decision.valid:
            self.get_logger().info(
                f'dist={decision.distance_m * 100:.1f}cm range={decision.range_m * 100:.1f}cm '
                f'e_long={decision.e_long_m * 100:+.1f}cm e_px={decision.e_px:+.0f}px '
                f'-> vx={decision.v_long:+.2f}m/s wz={decision.w_lat:+.2f}rad/s',
                throttle_duration_sec=1.0)
        else:
            self.get_logger().warn(
                f'停车（{decision.reason}）：vx=0 wz=0', throttle_duration_sec=2.0)


def main() -> None:
    rclpy.init()
    node = LogoTargetPub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
