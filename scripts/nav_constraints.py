#!/usr/bin/env python3
"""四舵轮导航的运动学约束核算（A-07）。

为什么需要这个脚本
------------------
"A 线实测到 vx=1.07、vy=2.26、wz=0"只证明全向横移链路是通的，
**不能**证明机器人满足机械约束。配置里的上限、加速度、停车距离必须算清楚，
否则"能跑到"和"刹得住"是两件事。

本脚本只做**离线核算**，不产生任何实测结论：
用 Nav2 配置里的速度/加速度上限，算出停车距离、停车时间、所需净空。
实车动力学（舵轮转向延迟、打滑、轮胎侧偏）仍然 UNKNOWN。

用法
----
    python3 scripts/nav_constraints.py                 # 打印核算表
    python3 scripts/nav_constraints.py --check         # 违反硬约束则非零退出
    python3 scripts/nav_constraints.py --json          # 机器可读
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = (
    REPO / "nvwa_br" / "nvwa_br_localization" / "nvwa_lidar_bringup"
    / "config" / "nav2_params_br.yaml"
)

# 停车净空的安全余量：控制器周期 + 通信 + 执行器响应。
# 这是**工程约定**，不是实测值。
REACTION_TIME_S = 0.2

# 视觉对齐需要的最小可用朝向容差。超过这个值等于"朝向不受约束"。
UNCONSTRAINED_YAW_RAD = math.pi / 2


@dataclass
class Constraints:
    max_vx: float
    max_vy: float
    max_wz: float
    max_accel_x: float
    max_decel_x: float
    max_accel_w: float
    yaw_goal_tolerance: float
    xy_goal_tolerance: float
    enable_rotation: bool
    use_rotate_to_heading: bool
    # 恢复行为（behavior_server）的旋转上下限。与控制器上限不一致会让
    # "脱困转得比导航慢 3 倍"，也让小角速度指令被垫高成 0.4 产生抖动。
    behavior_max_rotational_vel: float = 1.0
    behavior_min_rotational_vel: float = 0.4

    # 派生量
    @property
    def max_linear_speed(self) -> float:
        return max(self.max_vx, self.max_vy)

    @property
    def stopping_distance_m(self) -> float:
        """最大速度下的纯制动距离 v²/(2a)。"""
        return self.max_linear_speed ** 2 / (2.0 * abs(self.max_accel_x))

    @property
    def stopping_time_s(self) -> float:
        return self.max_linear_speed / abs(self.max_accel_x)

    @property
    def required_clearance_m(self) -> float:
        """停车所需净空：反应时间内的位移 + 制动距离。"""
        return self.max_linear_speed * REACTION_TIME_S + self.stopping_distance_m

    @property
    def rotational_limit_mismatch(self) -> bool:
        """恢复行为的旋转上限是否与控制器上限不一致。"""
        return abs(self.behavior_max_rotational_vel - self.max_wz) > 1e-9

    @property
    def rotational_dead_zone(self) -> bool:
        """是否存在"小于该值就被垫高"的死区。"""
        return self.behavior_min_rotational_vel > 0.0

    @property
    def yaw_unconstrained(self) -> bool:
        """朝向是否实际不受约束。"""
        return self.yaw_goal_tolerance >= UNCONSTRAINED_YAW_RAD


def analyse(path: Path = DEFAULT_CONFIG) -> Constraints:
    with path.open(encoding="utf-8") as handle:
        params = yaml.safe_load(handle)

    smoother = params["velocity_smoother"]["ros__parameters"]
    controller = params["controller_server"]["ros__parameters"]
    goal_checker = controller["general_goal_checker"]
    behavior = params.get("behavior_server", {}).get("ros__parameters", {})

    max_velocity = smoother["max_velocity"]
    max_accel = smoother["max_accel"]
    max_decel = smoother["max_decel"]

    return Constraints(
        max_vx=float(max_velocity[0]),
        max_vy=float(max_velocity[1]),
        max_wz=float(max_velocity[2]),
        max_accel_x=float(max_accel[0]),
        max_decel_x=float(max_decel[0]),
        max_accel_w=float(max_accel[2]),
        yaw_goal_tolerance=float(goal_checker["yaw_goal_tolerance"]),
        xy_goal_tolerance=float(goal_checker["xy_goal_tolerance"]),
        enable_rotation=bool(controller.get("enable_rotation", False)),
        use_rotate_to_heading=bool(controller.get("use_rotate_to_heading", False)),
        behavior_max_rotational_vel=float(behavior.get("max_rotational_vel", 1.0)),
        behavior_min_rotational_vel=float(behavior.get("min_rotational_vel", 0.0)),
    )


def findings(c: Constraints) -> list[tuple[str, str]]:
    """返回 (级别, 说明)。级别：INFO / WARN / UNKNOWN。"""
    items: list[tuple[str, str]] = []

    items.append((
        "INFO",
        f"最大线速度 {c.max_linear_speed:.2f} m/s"
        f"（vx {c.max_vx:.2f} / vy {c.max_vy:.2f}）",
    ))
    items.append((
        "INFO",
        f"最大角速度 {c.max_wz:.2f} rad/s；"
        f"直线加速度 {c.max_accel_x:.2f} m/s²，角加速度 {c.max_accel_w:.2f} rad/s²",
    ))
    items.append((
        "INFO",
        f"满速制动距离 {c.stopping_distance_m:.3f} m，"
        f"制动时间 {c.stopping_time_s:.3f} s",
    ))
    items.append((
        "WARN" if c.required_clearance_m > 1.0 else "INFO",
        f"停车净空需求 {c.required_clearance_m:.3f} m"
        f"（含 {REACTION_TIME_S:.1f} s 反应时间）"
        + ("，超过 1 m：规划必须留出这个余量" if c.required_clearance_m > 1.0 else ""),
    ))

    if c.yaw_unconstrained:
        items.append((
            "WARN",
            f"yaw_goal_tolerance={c.yaw_goal_tolerance:.2f} rad 等于"
            "「朝向不受约束」：导航结束时车身朝向是任意的",
        ))
    if not c.enable_rotation and not c.use_rotate_to_heading:
        items.append((
            "WARN",
            "enable_rotation 与 use_rotate_to_heading 都是 false："
            "控制器不会主动转向，终点朝向由路径决定，不可控",
        ))
        items.append((
            "UNKNOWN",
            "因此**不能**假设导航结束时的朝向满足视觉对齐所需的观测角度；"
            "若视觉需要特定朝向，必须由任务层显式下发转向，不能靠导航收敛",
        ))

    if c.rotational_limit_mismatch:
        items.append((
            "WARN",
            f"恢复行为旋转上限 {c.behavior_max_rotational_vel:.2f} rad/s "
            f"与控制器上限 {c.max_wz:.2f} rad/s 不一致："
            f"脱困时转得比导航慢 {c.max_wz / max(c.behavior_max_rotational_vel, 1e-9):.1f} 倍",
        ))
    if c.rotational_dead_zone:
        items.append((
            "WARN",
            f"min_rotational_vel={c.behavior_min_rotational_vel:.2f} rad/s："
            "小于该值的转角指令会被垫高，精确对齐时容易过冲/抖动",
        ))

    items.append((
        "UNKNOWN",
        "舵轮转向延迟 / 打滑 / 轮胎侧偏 / 实际减速度：**未实测**，"
        "需要实车数据（本脚本不产生任何实测结论）",
    ))
    return items


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="四舵轮导航运动学约束核算")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--check", action="store_true", help="有 WARN 则非零退出")
    parser.add_argument("--json", action="store_true", help="输出 JSON")
    args = parser.parse_args(argv)

    constraints = analyse(args.config)
    items = findings(constraints)

    if args.json:
        payload = asdict(constraints)
        payload.update({
            "max_linear_speed": constraints.max_linear_speed,
            "stopping_distance_m": constraints.stopping_distance_m,
            "stopping_time_s": constraints.stopping_time_s,
            "required_clearance_m": constraints.required_clearance_m,
            "yaw_unconstrained": constraints.yaw_unconstrained,
            "findings": [{"level": lvl, "text": text} for lvl, text in items],
        })
        print(json.dumps(payload, ensure_ascii=False, indent=2))
    else:
        print(f"配置：{args.config}")
        print("=" * 68)
        for level, text in items:
            print(f"[{level:7s}] {text}")

    if args.check and any(level != "INFO" for level, _ in items):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
