"""四舵轮导航运动学约束回归（A-07）。

"A 线实测 vx=1.07 / vy=2.26 / wz=0"只证明全向横移链路通了，
**不能**证明机器人满足机械约束。这里守住两件可核算的事：

1. 停车距离必须算得出来、且与配置一致 —— "能跑到"和"刹得住"是两件事；
2. 终点朝向**不受约束**这个事实必须被显式记录 —— 视觉对齐不能假设任意朝向。

实车动力学（舵轮转向延迟、打滑、侧偏）仍然是 UNKNOWN，本测试不产生实测结论。
"""
from __future__ import annotations

import importlib.util
import math
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
SCRIPT = REPO / "scripts" / "nav_constraints.py"


def _load():
    spec = importlib.util.spec_from_file_location("nav_constraints", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    # 必须先注册进 sys.modules：dataclass 在解析字段类型时会回头查
    # sys.modules[cls.__module__]，没注册就抛 AttributeError。
    sys.modules["nav_constraints"] = module
    spec.loader.exec_module(module)
    return module


mod = _load()


def test_stopping_distance_formula() -> None:
    """纯制动距离 = v² / (2a)。"""
    c = mod.Constraints(
        max_vx=2.0, max_vy=2.0, max_wz=1.0,
        max_accel_x=2.0, max_decel_x=-2.0, max_accel_w=1.0,
        yaw_goal_tolerance=0.1, xy_goal_tolerance=0.1,
        enable_rotation=True, use_rotate_to_heading=True,
    )
    assert c.stopping_distance_m == pytest.approx(2.0 * 2.0 / (2 * 2.0))


def test_stopping_time_formula() -> None:
    c = mod.Constraints(
        max_vx=3.0, max_vy=1.0, max_wz=1.0,
        max_accel_x=1.5, max_decel_x=-1.5, max_accel_w=1.0,
        yaw_goal_tolerance=0.1, xy_goal_tolerance=0.1,
        enable_rotation=True, use_rotate_to_heading=True,
    )
    # max_linear_speed 取 vx/vy 的较大者
    assert c.stopping_time_s == pytest.approx(3.0 / 1.5)


def test_required_clearance_exceeds_stopping_distance() -> None:
    """净空 = 反应时间位移 + 制动距离，必须严格大于制动距离。"""
    c = mod.analyse()
    assert c.required_clearance_m > c.stopping_distance_m
    assert c.required_clearance_m == pytest.approx(
        c.max_linear_speed * mod.REACTION_TIME_S + c.stopping_distance_m
    )


def test_config_limits_are_explicit() -> None:
    """速度/加速度上限必须是明确配置的数字，不能是默认值碰巧可用。"""
    c = mod.analyse()
    assert c.max_vx > 0
    assert c.max_vy > 0
    assert c.max_wz > 0
    assert c.max_accel_x > 0, "没有加速度上限就无法算停车距离"


def test_yaw_goal_tolerance_counts_as_unconstrained() -> None:
    """当前配置的朝向容差等于"朝向不受约束"，必须被识别出来。"""
    c = mod.analyse()
    assert c.yaw_goal_tolerance >= mod.UNCONSTRAINED_YAW_RAD
    assert c.yaw_unconstrained is True


def test_findings_record_the_heading_unconstrained_risk() -> None:
    """终点朝向不可控这件事必须在报告里明确写出来，不能靠人记得。"""
    c = mod.analyse()
    texts = " ".join(text for _level, text in mod.findings(c))
    assert "朝向不受约束" in texts
    assert "任务层显式下发转向" in texts


def test_findings_never_claim_hardware_measurement() -> None:
    """任何输出都不得把离线核算说成实测。"""
    c = mod.analyse()
    for _level, text in mod.findings(c):
        assert "实测" not in text or "未实测" in text, text


def test_script_check_mode_passes_on_current_config() -> None:
    """当前配置没有违反硬约束（WARN 不算违反，只是需要人看）。"""
    assert mod.main(["--config", str(mod.DEFAULT_CONFIG)]) == 0


def test_json_output_is_valid() -> None:
    import json

    c = mod.analyse()
    payload = {
        "max_linear_speed": c.max_linear_speed,
        "stopping_distance_m": c.stopping_distance_m,
        "yaw_unconstrained": c.yaw_unconstrained,
    }
    round_trip = json.loads(json.dumps(payload))
    assert round_trip["stopping_distance_m"] > 0
    assert math.isfinite(round_trip["stopping_distance_m"])


def test_rotational_limit_mismatch_is_reported() -> None:
    """恢复行为的旋转上限必须与控制器上限一致，否则脱困时转速差好几倍。"""
    c = mod.analyse()
    assert c.behavior_max_rotational_vel > 0
    if c.rotational_limit_mismatch:
        texts = " ".join(text for _level, text in mod.findings(c))
        assert "不一致" in texts
        assert "脱困时转得比导航慢" in texts


def test_rotational_dead_zone_is_reported() -> None:
    """min_rotational_vel > 0 会形成死区：小转角指令被垫高，精确对齐时过冲。"""
    c = mod.analyse()
    if c.rotational_dead_zone:
        texts = " ".join(text for _level, text in mod.findings(c))
        assert "垫高" in texts


def test_mismatch_property_pure_logic() -> None:
    c = mod.Constraints(
        max_vx=1.0, max_vy=1.0, max_wz=2.0,
        max_accel_x=1.0, max_decel_x=-1.0, max_accel_w=1.0,
        yaw_goal_tolerance=0.1, xy_goal_tolerance=0.1,
        enable_rotation=True, use_rotate_to_heading=True,
        behavior_max_rotational_vel=2.0, behavior_min_rotational_vel=0.0,
    )
    assert c.rotational_limit_mismatch is False
    assert c.rotational_dead_zone is False
