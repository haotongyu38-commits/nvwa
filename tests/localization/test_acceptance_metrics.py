"""A53-05：验收框架自身的回归测试。

守两件事：

1. **指标算法是对的**——恒定偏移必须被对齐消掉、真噪声必须被算出来、
   偏航在 ±pi 附近不能出现 2pi 的假误差。算错比不算更糟，
   因为它会给出一个看着可信的错误数字。
2. **报告不会把"没跑"说成"通过"**——这是本仓库已经吃过一次的亏：
   1068 个测试全绿，但下游是直接注入 `state=2` 的健康消息，
   真实的 Watchdog 根本没参与。
"""

from __future__ import annotations

import importlib.util
import math
import pathlib
import sys

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts/localization_acceptance.py"


def _load():
    spec = importlib.util.spec_from_file_location("localization_acceptance", SCRIPT)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules["localization_acceptance"] = module
    spec.loader.exec_module(module)
    return module


acc = _load()


def write_csv(path: pathlib.Path, t, x, y, yaw) -> pathlib.Path:
    lines = ["t,x,y,yaw"]
    # 必须先把 numpy 标量转成内置 float 再格式化。
    # numpy 2.x 起 repr(np.float64(0.0)) 是 'np.float64(0.0)' 而不是 '0.0'，
    # 直接 !r 会把这种文本写进 CSV，genfromtxt 解析成全 NaN，
    # 于是所有用例都以"含 NaN/Inf"失败——看着像生产代码坏了，其实是测试脚手架。
    lines += [
        f"{float(ti)!r},{float(xi)!r},{float(yi)!r},{float(yi_yaw)!r}"
        for ti, xi, yi, yi_yaw in zip(t, x, y, yaw)
    ]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def straight(n: int = 50, speed: float = 0.1, dt: float = 0.1):
    t = np.arange(n) * dt
    x = speed * t
    return t, x, np.zeros(n), np.zeros(n)


# ---- 轨迹读取的严格性 ----


def test_missing_column_is_rejected(tmp_path: pathlib.Path) -> None:
    path = tmp_path / "bad.csv"
    path.write_text("t,x,y\n0,0,0\n0.1,0.1,0\n", encoding="utf-8")
    with pytest.raises(ValueError, match="缺少列"):
        acc.load_trajectory(path)


def test_nan_is_rejected_not_treated_as_zero(tmp_path: pathlib.Path) -> None:
    """未知量不能当成 0 参与评测——那会凭空产生一个"完美"的误差值。"""
    t, x, y, yaw = straight(5)
    x = x.copy()
    x[2] = np.nan
    path = write_csv(tmp_path / "nan.csv", t, x, y, yaw)
    with pytest.raises(ValueError, match="NaN"):
        acc.load_trajectory(path)


def test_non_monotonic_time_is_rejected(tmp_path: pathlib.Path) -> None:
    """时间倒退会让"年龄"变负，过期判定永远不成立。"""
    t, x, y, yaw = straight(5)
    t = t.copy()
    t[3] = t[1]
    path = write_csv(tmp_path / "back.csv", t, x, y, yaw)
    with pytest.raises(ValueError, match="严格递增"):
        acc.load_trajectory(path)


def test_single_sample_is_rejected(tmp_path: pathlib.Path) -> None:
    path = write_csv(tmp_path / "one.csv", [0.0], [0.0], [0.0], [0.0])
    with pytest.raises(ValueError, match="无法评测"):
        acc.load_trajectory(path)


# ---- 指标算法 ----


def test_perfect_trajectory_has_zero_error(tmp_path: pathlib.Path) -> None:
    t, x, y, yaw = straight()
    gt = acc.load_trajectory(write_csv(tmp_path / "gt.csv", t, x, y, yaw))
    est = acc.load_trajectory(write_csv(tmp_path / "est.csv", t, x, y, yaw))
    result = acc.evaluate(est, gt)
    assert result.ate["rmse"] == pytest.approx(0.0, abs=1e-9)
    assert result.yaw["rmse"] == pytest.approx(0.0, abs=1e-9)


def test_constant_offset_is_removed_by_alignment(tmp_path: pathlib.Path) -> None:
    """真值和估计常在不同原点起步；直接算 ATE 会把坐标系差异算成定位误差。"""
    t, x, y, yaw = straight()
    gt = acc.load_trajectory(write_csv(tmp_path / "gt.csv", t, x, y, yaw))
    est = acc.load_trajectory(
        write_csv(tmp_path / "est.csv", t, x + 5.0, y + 3.0, yaw)
    )
    result = acc.evaluate(est, gt)
    assert result.ate["rmse"] < 1e-6, "纯平移偏移应该被对齐消掉"


def test_real_error_is_measured(tmp_path: pathlib.Path) -> None:
    t, x, y, yaw = straight()
    rng = np.random.default_rng(7)
    noisy = x + rng.normal(0.0, 0.01, size=x.size)
    gt = acc.load_trajectory(write_csv(tmp_path / "gt.csv", t, x, y, yaw))
    est = acc.load_trajectory(write_csv(tmp_path / "est.csv", t, noisy, y, yaw))
    result = acc.evaluate(est, gt)
    assert 0.0 < result.ate["rmse"] < 0.05
    assert result.ate["max"] >= result.ate["median"]


def test_yaw_error_wraps_around_pi(tmp_path: pathlib.Path) -> None:
    """0.02 和 -0.02 相差 0.04 rad，不是 6.24 rad。"""
    t = np.arange(20) * 0.1
    x = np.zeros(20)
    y = np.zeros(20)
    gt_yaw = np.full(20, math.pi - 0.02)
    est_yaw = np.full(20, -math.pi + 0.02)
    gt = acc.load_trajectory(write_csv(tmp_path / "gt.csv", t, x, y, gt_yaw))
    est = acc.load_trajectory(write_csv(tmp_path / "est.csv", t, x, y, est_yaw))
    result = acc.evaluate(est, gt)
    assert result.yaw["max"] == pytest.approx(math.degrees(0.04), abs=1e-6)


def test_non_overlapping_trajectories_are_rejected(tmp_path: pathlib.Path) -> None:
    t1, x, y, yaw = straight(10)
    t2 = t1 + 1000.0
    gt = acc.load_trajectory(write_csv(tmp_path / "gt.csv", t2, x, y, yaw))
    est = acc.load_trajectory(write_csv(tmp_path / "est.csv", t1, x, y, yaw))
    with pytest.raises(ValueError, match="重叠"):
        acc.evaluate(est, gt)


def test_coverage_reports_used_fraction(tmp_path: pathlib.Path) -> None:
    """估计轨迹比真值长时，只有重叠段参与评测，且要如实报告。"""
    t, x, y, yaw = straight(50)
    gt = acc.load_trajectory(write_csv(tmp_path / "gt.csv", t[:20], x[:20], y[:20], yaw[:20]))
    est = acc.load_trajectory(write_csv(tmp_path / "est.csv", t, x, y, yaw))
    result = acc.evaluate(est, gt)
    assert result.coverage["overlapping_samples"] == 20
    assert 0.0 < result.coverage["used_fraction"] < 1.0


def test_rpe_detects_local_inconsistency(tmp_path: pathlib.Path) -> None:
    """整体平移对齐后 ATE 可以为 0，但局部节奏错乱必须被 RPE 抓到。"""
    t, x, y, yaw = straight(60)
    scrambled = x.copy()
    scrambled[30:] += 0.05   # 后半段整体跳 5 cm
    gt = acc.load_trajectory(write_csv(tmp_path / "gt.csv", t, x, y, yaw))
    est = acc.load_trajectory(write_csv(tmp_path / "est.csv", t, scrambled, y, yaw))
    result = acc.evaluate(est, gt, rpe_delta_s=1.0)
    assert result.rpe["max"] > 0.0, "局部跳变必须体现在 RPE 上"


# ---- 报告不许把没跑的算成通过 ----


def test_hardware_scenarios_are_not_run_without_hardware() -> None:
    report = acc.build_report({"software"})
    hardware = [r for r in report["scenarios"] if r["requires"] == "hardware"]
    assert hardware, "矩阵里必须包含实车场景"
    for row in hardware:
        assert row["status"] == "NOT_RUN", (
            f"{row['id']} 在没有实车的情况下被标成了 {row['status']}"
        )
        assert "reason" in row


def test_report_is_incomplete_until_everything_is_evaluated() -> None:
    report = acc.build_report({"software", "hardware", "rosbag"})
    assert report["summary"]["evaluated"] == 0
    assert report["summary"]["verdict"] == "INCOMPLETE", (
        "只有依赖具备不算完成，必须真的产出证据"
    )
    assert report["summary"]["ready_but_unrun"] > 0


def test_no_scenario_is_ever_passed_without_evidence() -> None:
    for available in ({"software"}, {"software", "rosbag"}, {"software", "hardware"}):
        report = acc.build_report(available)
        for row in report["scenarios"]:
            assert row["status"] in {"READY", "NOT_RUN"}, (
                f"{row['id']} 在 {available} 条件下出现了 {row['status']}"
            )


def test_report_carries_honesty_note() -> None:
    report = acc.build_report({"software"})
    assert "不含任何实车结论" in report["honesty"]


def test_evaluated_scenario_records_evidence() -> None:
    report = acc.build_report(
        {"software"}, evals={"S12": {"ate_m": {"rmse": 0.01}}}
    )
    row = next(r for r in report["scenarios"] if r["id"] == "S12")
    assert row["status"] == "EVALUATED"
    assert row["evidence"]["ate_m"]["rmse"] == 0.01
    assert report["summary"]["evaluated"] == 1
