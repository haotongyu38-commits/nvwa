"""守 A53-01 能力边界在代码里的落点。

`docs/acceptance/acceptance_matrix.md` 第 I 节规定：
没有 RegistrationEvidence 时，不得声明 GLOBAL_TRACKING 代表定位可信。
这里把规定**钉在代码上**，防止有人为了"让车动起来"悄悄绕过去。

被守的五条：
  1. 不存在任何人工开关能替代证据（曾经的 `registration_evidence_available`
     是个 bool，凭"我说它可信"就放行——那和"没发现异常"一样不构成证据）；
  2. 证据缺失时必须落 DEGRADED，不能是 TRACKING；
  3. `identity_frames` 不得参与状态判定（诊断量就是诊断量）；
  4. `global_pose_valid` 必须严格等于 `state == 2`，不能放宽成 `>= 2`；
  5. 证据必须绑定到实际使用的 TF，且未知协方差不能填 0。

第 4 条是整条链的闸门：`global_pose_valid` 为 false 时，
mission / tower_clearance / usart 全部拒绝，底盘速度闸门也会拒发。
把它放宽成 `>= 2` 等于一次性绕过所有下游保护。
"""

from __future__ import annotations

import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[2]
PKG = ROOT / "nvwa_br/nvwa_br_localization/nvwa_localization_watchdog"
SRC = PKG / "src"
INC = PKG / "include/nvwa_localization_watchdog"


def core_cpp() -> str:
    return (SRC / "watchdog_core.cpp").read_text(encoding="utf-8")


def node_cpp() -> str:
    return (SRC / "watchdog_node.cpp").read_text(encoding="utf-8")


def core_hpp() -> str:
    return (INC / "watchdog_core.hpp").read_text(encoding="utf-8")


def gate_hpp() -> str:
    return (INC / "registration_evidence_gate.hpp").read_text(encoding="utf-8")


def gate_cpp() -> str:
    return (SRC / "registration_evidence_gate.cpp").read_text(encoding="utf-8")


def test_no_manual_switch_can_grant_trust() -> None:
    """人工布尔开关不得成为可信依据。"""
    assert "registration_evidence_available" not in core_hpp(), (
        "不得重新引入人手开关：凭人工标志放行等于没有证据"
    )
    assert "registration_evidence_available" not in node_cpp()


def test_missing_evidence_is_degraded_not_tracking() -> None:
    """证据缺失时必须落到 DEGRADED。"""
    src = core_cpp()
    assert "evidence_.verdict(" in src, "状态必须由证据门判定驱动"
    idx = src.index("evidence_.verdict(")
    window = src[idx : idx + 700]
    assert "report_.state = 3;" in window, "证据不成立时必须 DEGRADED(3)"
    assert "if (!evidence.verified)" in window


def test_only_verified_evidence_reaches_tracking() -> None:
    """GLOBAL_TRACKING 只能在 evidence.verified 成立后出现。"""
    src = core_cpp()
    assert src.count("report_.state = 2;") == 1, (
        "TRACKING 只能有一个出口；多一个出口就多一条绕过证据的路径"
    )
    idx = src.index("report_.state = 2;")
    guard = src.rindex("if (!evidence.verified)", 0, idx)
    between = src[guard:idx]
    assert "return;" in between, (
        "证据不成立的分支必须提前 return，否则会顺序落到 state=2"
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
    assert (
        "report_.tf_receipt_age_s = std::max(0.0, now_s - last_correction_receipt_s_);" in src
    )
    assert "report_.tf_stale = report_.tf_age_s > params_.tf_timeout_s;" in src


def test_evidence_must_bind_to_the_tf_in_use() -> None:
    """证据与位姿必须同源：说"这次配准很好"而位姿来自另一帧，等于没验证。"""
    src = core_cpp()
    assert "evidence_.verdict(now_s, last_correction_source_s_)" in src, (
        "判定时必须把当前实际使用的 TF 源时间戳传进去做绑定校验"
    )
    gate = gate_cpp()
    assert "EVIDENCE_TF_MISMATCH" in gate
    assert "kTfMismatch" in gate_hpp()


def test_unknown_covariance_is_rejected_not_treated_as_zero() -> None:
    """拿不到协方差就不能证明未退化；填 0 会被当成"完美精度"。"""
    gate = gate_cpp()
    assert "kCovarianceUnknown" in gate_hpp()
    assert "POSE_COVARIANCE_UNKNOWN" in gate
    # 判据只有一份实现：Gate 必须调用数学库，而不是自己再写一套对角元比较。
    # 曾经这里只比 x/y/z/yaw 四个对角元的上限，负方差与强相关退化都能通过。
    assert "validateRosCovariance" in gate, (
        "协方差判据必须复用 nvwa_registration_health，不能另写一套"
    )
    assert "fill(0.0)" not in gate, "无证据时不许把协方差填成 0（0 = 完美精度）"


def test_prior_map_identity_is_enforced() -> None:
    """不知道用的是哪张先验图，就无法证明位姿对得上真实场地。"""
    gate = gate_cpp()
    assert "expected_map_id_.empty()" in gate, (
        "未配置先验图身份时必须判不匹配，不能默认放行"
    )
    assert "PRIOR_MAP_MISMATCH" in gate


# ---- 轴序：数值合理但轴标错的矩阵，比没有更危险 ----

MSG = ROOT / "nvwa_interfaces/msg/RegistrationEvidence.msg"


def test_covariance_ordering_trap_is_documented() -> None:
    """small_gicp 的 H 是 [rx,ry,rz,tx,ty,tz]，ROS 协方差是 (x,y,z,rx,ry,rz)。

    直接把 H 当协方差填进去，不会报错、不会崩溃、诊断全绿，
    只是判断的是错的方向。这种错误只能靠文档与评审挡住，靠测试挡不住，
    所以必须确保发布端看得到这条警告。
    """
    text = MSG.read_text(encoding="utf-8")
    assert "rx, ry, rz, tx, ty, tz" in text, "必须写明 small_gicp 的切空间顺序"
    assert "轴序陷阱" in text
    assert "covarianceFromInformation" in text, (
        "必须指向唯一实现了轴序重排的函数，不要让发布端自己再推一遍"
    )
    assert "residual_scale" in text, (
        "必须写明 H^-1 需要乘上残差尺度 σ 才是米制不确定度"
    )


def test_degeneracy_module_still_declares_the_same_order() -> None:
    """两处对 H 顺序的说法必须一致，否则迟早有一处是错的。"""
    hpp = (
        ROOT / "nvwa_br/nvwa_br_localization/nvwa_registration_health/"
        "include/nvwa_registration_health/degeneracy.hpp"
    )
    assert hpp.is_file(), (
        "nvwa_registration_health 消失了？它持有 H 轴序的唯一权威说明，"
        "若已合并到别处，请同步更新 RegistrationEvidence.msg 的引用。"
    )
    text = hpp.read_text(encoding="utf-8")
    assert "[rx, ry, rz, tx, ty, tz]" in text


# ---- A53-F08：接口名必须在代码、文档、契约里完全一致 ----

EVIDENCE_TOPIC = "/br/localization/registration_evidence"


def test_evidence_topic_name_matches_between_code_and_docs() -> None:
    """契约文档与实际订阅必须同名。

    两侧话题名不一致时，本地单测全绿（各自测各自的常量），
    一到 C 线联调就是"发了没人收"。这类错误只有靠交叉核对才能提前发现。
    """
    node_path = (
        ROOT / "nvwa_br" / "nvwa_br_localization" / "nvwa_localization_watchdog"
        / "src" / "watchdog_node.cpp"
    )
    src = node_path.read_text(encoding="utf-8")
    assert f'"{EVIDENCE_TOPIC}"' in src, "Watchdog 的默认订阅名必须与契约一致"

    for doc in (
        ROOT / "docs" / "lidar" / "registration_evidence_contract.md",
        ROOT / "docs" / "lidar" / "A_LINE_STATUS.md",
    ):
        text = doc.read_text(encoding="utf-8")
        assert EVIDENCE_TOPIC in text, f"{doc.name} 里没有写正确的话题名"

    stale = "/br/registration/evidence"
    for path in (node_path, ROOT / "docs" / "lidar" / "registration_evidence_contract.md"):
        assert stale not in path.read_text(encoding="utf-8"), (
            f"{path.name} 里还留着旧话题名 {stale}"
        )


def test_message_declares_registration_epoch() -> None:
    """重启隔离要靠会话身份：序号单独用不够（重启后序号会复用）。"""
    text = (
        ROOT / "nvwa_interfaces" / "msg" / "RegistrationEvidence.msg"
    ).read_text(encoding="utf-8")
    assert "uint64 registration_epoch" in text
    gate = gate_hpp()
    assert "kEpochChanged" in gate, "门里必须能识别会话切换"
    assert "REGISTRATION_EPOCH_CHANGED" in gate_cpp() or (
        "REGISTRATION_EPOCH_CHANGED" in gate_hpp())


def test_message_declares_registration_sequence() -> None:
    """防重放要靠序号，序号必须在协议里，不能靠时间戳猜。"""
    text = (
        ROOT / "nvwa_interfaces" / "msg" / "RegistrationEvidence.msg"
    ).read_text(encoding="utf-8")
    assert "uint64 registration_sequence" in text
    assert "重放" in text or "重复" in text, "必须说明这个字段是干什么的"
