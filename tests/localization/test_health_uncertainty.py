"""定位不确定性不得填零（A-04 回归）。

为什么要守这条
--------------
`LocalizationHealth.position_std_m` / `yaw_std_rad` 是"定位误差有多大"的**测量结果**。
没有可信协方差时填 0，语义上是"定位误差为零"——而下游确实这么信：

    mission_generator.cpp:      !std::isfinite(h_->position_std_m) || ... || h_->position_std_m > .05
    tower_clearance_node.cpp:   !std::isfinite(health_->position_std_m) || ... > .05

于是"从未测量"会被当成"完美精度"放行，直接污染五色石放置与塔体认证的判定。

AGENTS.md 的规则是：不可观测 -> UNKNOWN。未知误差必须表达成 NaN（UNKNOWN），
让下游的 `isfinite` 检查自然地把不可信数据拒掉，而不是编一个 0 出来。

本测试是静态检查：只要有人再把这两个字段写回 0.0，就红。
"""
from __future__ import annotations

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]

FIELDS = ("position_std_m", "yaw_std_rad")

# 生产 LocalizationHealth 的源文件（消费者不需要受这条约束）。
PRODUCERS = (
    REPO / "nvwa_br" / "nvwa_br_localization" / "nvwa_localization_watchdog"
    / "src" / "watchdog_node.cpp",
    REPO / "nvwa_br" / "nvwa_br_localization" / "point_lio_adapter"
    / "src" / "localization_node.cpp",
)


def _assignments(path: Path, field: str):
    """返回该文件里所有 `xxx.field = ...;` 的右侧表达式。"""
    text = path.read_text(encoding="utf-8")
    pattern = re.compile(rf"^\s*[\w\.>\-]*\b{field}\s*=\s*([^;]+);", re.MULTILINE)
    return [m.group(1).strip() for m in pattern.finditer(text)]


def test_producers_exist() -> None:
    for path in PRODUCERS:
        assert path.is_file(), f"找不到生产者：{path}"


def test_uncertainty_is_nan_not_zero() -> None:
    problems = []
    for path in PRODUCERS:
        for field in FIELDS:
            values = _assignments(path, field)
            assert values, f"{path.name} 里没有给 {field} 赋值？路径可能变了"
            for value in values:
                if not value.startswith("std::numeric_limits<float>::quiet_NaN()"):
                    problems.append(f"{path.name}: {field} = {value}")
    assert not problems, (
        "定位不确定性必须填 NaN（UNKNOWN），不能填 0 或任何具体数字——"
        "下游会把具体数字当成测量结果：\n  " + "\n  ".join(problems)
    )


def test_no_zero_literal_for_uncertainty() -> None:
    """再兜一层：0.0f / 0 这种字面量绝不能出现在这两个字段上。"""
    zero_like = re.compile(r"^[0.]+f?$")
    for path in PRODUCERS:
        for field in FIELDS:
            for value in _assignments(path, field):
                assert not zero_like.match(value), (
                    f"{path.name}: {field} = {value} —— 0 表示'零误差'，"
                    "未知必须用 NaN"
                )
