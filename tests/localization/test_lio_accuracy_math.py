"""精度测试包的纯数学回归（不依赖 ROS 运行时）。

重点钉住两件容易出错的事：
  1. 一原地转 360° 时航向必须**解卷绕**累加，不能取末值——否则 360° 会被算成 0°。
  2. 真值缺失时必须如实说"未提供"，不能拿里程计自己的数字互相印证。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

_PKG = (Path(__file__).resolve().parents[2]
        / "tools" / "accuracy" / "nvwa_lio_accuracy")
if str(_PKG) not in sys.path:
    sys.path.insert(0, str(_PKG))

from nvwa_lio_accuracy.plan_math import (  # noqa: E402
    analyze_path,
    thin_indices,
)
from nvwa_lio_accuracy.track_math import (  # noqa: E402
    Track,
    format_report,
    is_still,
    signed_yaw_error,
    wrap_pi,
    yaw_from_quaternion,
)


# ---- 四元数与角度 ----

def test_yaw_identity_is_zero():
    assert yaw_from_quaternion(0.0, 0.0, 0.0, 1.0) == pytest.approx(0.0)


def test_yaw_ninety_degrees():
    half = math.pi / 4.0
    yaw = yaw_from_quaternion(0.0, 0.0, math.sin(half), math.cos(half))
    assert yaw == pytest.approx(math.pi / 2.0, abs=1e-9)


def test_yaw_rejects_zero_quaternion():
    # 零四元数不是合法姿态，必须返回 NaN 让上层拒绝，而不是当成朝向 0。
    assert math.isnan(yaw_from_quaternion(0.0, 0.0, 0.0, 0.0))


def test_yaw_rejects_nan():
    assert math.isnan(yaw_from_quaternion(float("nan"), 0.0, 0.0, 1.0))


def test_wrap_pi_collapses_full_turn_to_zero():
    assert wrap_pi(2.0 * math.pi) == pytest.approx(0.0, abs=1e-9)
    assert wrap_pi(-2.0 * math.pi) == pytest.approx(0.0, abs=1e-9)


# ---- 轨迹累积 ----

def test_path_length_exceeds_displacement_when_wiggling():
    track = Track()
    for index, y in enumerate([0.0, 0.5, 0.0, 0.5, 0.0]):
        track.add(float(index), 0.0, y, 0.0)
    assert track.path_length == pytest.approx(2.0)
    assert track.displacement()[2] == pytest.approx(0.0, abs=1e-9)


def test_straight_line_path_equals_displacement():
    track = Track()
    for index in range(11):
        track.add(float(index), float(index) * 0.5, 0.0, 0.0)
    assert track.path_length == pytest.approx(5.0)
    assert track.displacement()[2] == pytest.approx(5.0)


def test_lateral_deviation_detects_sideways_wander():
    track = Track()
    # 沿 x 前进 1 m，中途在 y 方向偏出 0.2 m
    for x, y in [(0.0, 0.0), (0.5, 0.2), (1.0, 0.0)]:
        track.add(x, x, y, 0.0)
    assert track.max_lateral_deviation() == pytest.approx(0.2)


def test_lateral_deviation_is_nan_for_closed_loop():
    # 首尾重合时"起点→终点连线"退化，不能返回 0 假装完美
    track = Track()
    for x, y in [(0.0, 0.0), (1.0, 0.0), (0.0, 0.0)]:
        track.add(x, x, y, 0.0)
    assert math.isnan(track.max_lateral_deviation())


# ---- 航向解卷绕（本轮最关键的回归）----

def test_full_rotation_accumulates_360_not_zero():
    track = Track()
    steps = 36
    for index in range(steps + 1):
        yaw = -math.pi + (2.0 * math.pi * index / steps)
        if yaw > math.pi:
            yaw -= 2.0 * math.pi
        track.add(float(index), 0.0, 0.0, yaw)
    # 取末值会得到接近 0 的数；解卷绕累加必须得到±2π
    assert abs(track.yaw_total) == pytest.approx(2.0 * math.pi, abs=1e-6)


def test_yaw_crosses_pi_without_jump():
    track = Track()
    # 跨越 +pi 边界的小幅转动，不能产生 -2π 的假跳变
    for index, yaw in enumerate([3.0, 3.1, -3.1, -3.0]):
        track.add(float(index), 0.0, 0.0, yaw)
    assert abs(track.yaw_total) < 0.5


# ---- 静止判定 ----

def test_pure_rotation_is_not_still():
    track = Track()
    for index in range(20):
        track.add(index * 0.1, 0.0, 0.0, index * 0.05)
    # 只看线速度会把原地旋转误判成静止；必须同时看角速度
    assert not is_still(track, eps_linear_mps=0.02, eps_angular_rps=0.02,
                        window_s=1.5)


def test_pure_lateral_motion_is_not_still():
    track = Track()
    for index in range(20):
        track.add(index * 0.1, 0.0, index * 0.05, 0.0)
    assert not is_still(track, eps_linear_mps=0.02, eps_angular_rps=0.02,
                        window_s=1.5)


def test_genuinely_still_is_still():
    track = Track()
    for index in range(20):
        track.add(index * 0.1, 0.0, 0.0, 0.0)
    assert is_still(track, eps_linear_mps=0.02, eps_angular_rps=0.02,
                    window_s=1.5)


# ---- 报告诚实性 ----

def test_report_says_truth_missing_instead_of_faking_error():
    track = Track()
    for index in range(10):
        track.add(float(index), index * 0.5, 0.0, 0.0)
    text = "\n".join(format_report(track, "linear", truth_length_m=0.0))
    assert "未提供真值" in text
    assert "端点误差" in text


def test_report_computes_signed_error_when_truth_known():
    track = Track()
    for index in range(11):
        track.add(float(index), index * 0.5, 0.0, 0.0)   # 走 5.0 m
    text = "\n".join(format_report(track, "linear", truth_length_m=5.0))
    assert "+0.000 m" in text


def test_loop_report_names_closure_error():
    track = Track()
    for x, y in [(0.0, 0.0), (2.0, 0.0), (2.0, 1.0), (0.1, 0.05)]:
        track.add(x, x, y, 0.0)
    text = "\n".join(format_report(track, "loop"))
    assert "闭环误差" in text


def test_rotation_report_uses_degrees():
    track = Track()
    for index in range(37):
        yaw = -math.pi + (2.0 * math.pi * index / 36)
        track.add(float(index), 0.0, 0.0, wrap_pi(yaw))
    text = "\n".join(format_report(track, "rotation", truth_yaw_deg=360.0))
    assert "累计航向" in text
    assert "航向误差" in text


def test_unknown_method_raises():
    with pytest.raises(ValueError):
        format_report(Track(), "spiral")


# ---- 路径分析 ----

def test_analyze_path_reports_per_segment_motion():
    summary = analyze_path([(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 1.0, math.pi / 2)])
    assert summary.total_length_m == pytest.approx(2.0)
    assert len(summary.segments) == 2
    assert summary.segments[0].dx_m == pytest.approx(1.0)
    assert summary.segments[1].dy_m == pytest.approx(1.0)
    assert summary.net_turn_deg == pytest.approx(90.0)


def test_analyze_path_skips_non_finite_points():
    summary = analyze_path([
        (0.0, 0.0, 0.0),
        (float("nan"), 0.0, 0.0),
        (2.0, 0.0, 0.0),
    ])
    assert summary.total_length_m == pytest.approx(2.0)


def test_analyze_path_needs_two_points():
    assert analyze_path([(0.0, 0.0, 0.0)]).segments == ()


def test_thin_indices_keeps_endpoints():
    picked = thin_indices(100, 10)
    assert picked[0] == 0
    assert picked[-1] == 99
    assert len(picked) <= 11


def test_thin_indices_noop_when_under_limit():
    assert thin_indices(5, 10) == [0, 1, 2, 3, 4]


# ---- 航向误差必须方向感知 ----
#
# 实测踩过：逆时针转一圈，里程计累计 -358°，真值填 360，naive 相减得到
# -718°，荒谬到没法解读。真值按绝对值填（转一圈就是 360），
# 方向由实测转角决定。

@pytest.mark.parametrize("measured,truth,expected", [
    (358.0, 360.0, -2.0),      # 顺时针少转 2 度
    (-358.0, 360.0, +2.0),     # 逆时针少转 2 度（不能是 -718）
    (362.0, 360.0, +2.0),      # 转过头
    (-362.0, 360.0, -2.0),
    (180.0, 360.0, -180.0),    # 只转一半
    (0.0, 360.0, -360.0),      # 完全没动
    (359.6, 360.0, -0.4),      # 很准
    (90.0, 90.0, 0.0),         # 四分之一圈也对
    (-90.0, 90.0, 0.0),
])
def test_signed_yaw_error_is_direction_aware(measured, truth, expected):
    assert signed_yaw_error(measured, truth) == pytest.approx(
        expected, abs=1e-9)


def test_signed_yaw_error_never_explodes():
    """任何组合都不该出现"两数相加"量级的荒谬误差。"""
    for measured in (-720.0, -360.0, -358.0, -1.0, 0.0, 1.0, 358.0, 360.0):
        for truth in (0.0, 90.0, 180.0, 360.0, -360.0):
            error = signed_yaw_error(measured, truth)
            assert abs(error) <= max(abs(measured), abs(truth)) + 1e-9, (
                f"实测 {measured}° 真值 {truth}° 得到误差 {error}°")


def test_rotation_report_uses_direction_aware_error():
    """报告里必须出现方向标签和每圈折算误差，别再让人自己算。"""
    track = Track()
    steps = 84
    for index in range(steps + 1):
        yaw = wrap_pi(math.radians(-358.0) * index / steps)
        track.add(index * 0.1, 0.0, 0.0, yaw)

    lines = "\n".join(format_report(
        track, "rotation", truth_yaw_deg=360.0))
    assert "逆时针" in lines, "报告没标旋转方向"
    assert "+2.00°" in lines, f"逆时针误差应为 +2.00°，实际报告：\n{lines}"
    assert "-718" not in lines, "又出现 naive 相减的荒谬值"
    assert "每 360° 折算误差" in lines

