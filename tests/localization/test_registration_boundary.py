"""守 A-05 能力边界在代码里的落点。

`docs/acceptance/acceptance_matrix.md` 第 I 节规定：
没有 RegistrationEvidence 时，不得声明 GLOBAL_TRACKING 代表定位可信。
这里把这个规定**钉在代码上**，防止有人为了"让车动起来"悄悄绕过去。

被守的四条：
  1. `registration_evidence_available` 默认必须是 false；
  2. 无证据时必须给出 DEGRADED + REGISTRATION_UNVERIFIED；
  3. `identity_frames` 不得再参与状态判定（诊断量就是诊断量）；
  4. `global_pose_valid` 必须严格等于 `state == 2`，不能放宽成 `>= 2`。

第 4 条是整条链的关键：`global_pose_valid` 为 false 时，
mission / tower_clearance / usart 全部拒绝，底盘速度闸门也会拒发。
把它放宽成 `>= 2` 等于一次性绕过所有下游保护。
"""

from __future__ import annotations

import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[2]
WATCHDOG_SRC = ROOT / "nvwa_br/nvwa_br_localization/nvwa_localization_watchdog/src"
CORE_HPP = (
    ROOT
    / "nvwa_br/nvwa_br_localization/nvwa_localization_watchdog/include"
    / "nvwa_localization_watchdog/watchdog_core.hpp"
)


def core_cpp() -> str:
    return (WATCHDOG_SRC / "watchdog_core.cpp").read_text(encoding="utf-8")


def node_cpp() -> str:
    return (WATCHDOG_SRC / "watchdog_node.cpp").read_text(encoding="utf-8")


def test_evidence_flag_defaults_to_false() -> None:
    """默认必须没有证据。改成 true 等于无条件放行 GLOBAL_TRACKING。"""
    hpp = CORE_HPP.read_text(encoding="utf-8")
    assert "bool registration_evidence_available = false;" in hpp, (
        "WatchdogParams::registration_evidence_available 默认必须是 false"
    )
    # 节点声明处也必须是 false
    node = node_cpp()
    assert 'declare_parameter<bool>(\n      "registration_evidence_available", false)' in node or (
        '"registration_evidence_available", false' in node
    ), "节点参数默认值必须是 false"


def test_unverified_is_degraded_not_tracking() -> None:
    """没有证据时必须落到 DEGRADED + REGISTRATION_UNVERIFIED。"""
    src = core_cpp()
    assert "REGISTRATION_UNVERIFIED" in src
    # 找到那一分支，确认 state 是 3（DEGRADED）而不是 2
    idx = src.index("REGISTRATION_UNVERIFIED")
    window = src[max(0, idx - 400) : idx]
    assert "report_.state = 3;" in window, (
        "REGISTRATION_UNVERIFIED 必须对应 DEGRADED(3)，不能是 TRACKING(2)"
    )


def test_identity_frames_is_not_a_state_decision() -> None:
    """单位阵无法区分"配准成功且在初始位姿"与"从未配准"，不能定状态。"""
    src = core_cpp()
    assert "NO_GLOBAL_CORRECTION" not in src, (
        "identity 判据不得再产生 ODOM_ONLY 状态（A-05.1）"
    )
    assert "identity_frames_ >= params_.identity_correction_frames" not in src, (
        "identity_frames 不得再参与状态分支"
    )
    # 但仍然要作为诊断量累计
    assert "report_.identity_frames" in src, "identity_frames 必须保留为诊断量"


def test_global_pose_valid_is_strictly_tracking() -> None:
    """`global_pose_valid` 放宽成 >=2 会一次性绕过全部下游保护。"""
    node = node_cpp()
    assert "global_pose_valid = (r.state == 2)" in node, (
        "global_pose_valid 必须严格等于 state==2；放宽会绕过所有下游保护"
    )
    for loosened in ("r.state >= 2", "r.state > 1", "r.state >= 1"):
        assert loosened not in node, f"不得把判定放宽为 {loosened}"


def test_tf_age_uses_source_stamp_not_receipt() -> None:
    """旧 TF 不会因为刚被读到就变新鲜。"""
    src = core_cpp()
    assert "report_.tf_age_s = std::max(0.0, now_s - last_correction_source_s_);" in src
    assert "report_.tf_receipt_age_s = std::max(0.0, now_s - last_correction_receipt_s_);" in src
    # 陈旧判定必须用源时间戳
    assert "report_.tf_stale = report_.tf_age_s > params_.tf_timeout_s;" in src
