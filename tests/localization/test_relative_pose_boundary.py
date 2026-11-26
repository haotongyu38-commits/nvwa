"""A53-04：B 线的 T_BR_TR 只能当交接诊断，不能变成定位证据。

为什么这条要单独守
------------------
TR 是**会动的**。车载 AprilTag 给的是一个移动目标相对于 BR 的位姿，
它和"BR 在场地里的绝对位置"是两件完全不同的事。

如果它被顺手接进定位链，后果是：
  - 车会认为自己"有全局位姿"，因为有一个看着很精确的相对位姿；
  - 一旦 TR 移动，map->odom 会跟着漂，而系统认为这就是配准结果；
  - 下游 mission / tower_clearance 全部按"定位可信"放行。

最要命的是它**看起来更准**：近距离 Tag 的相对位姿 P95 可能只有 20 mm，
比 GICP 好得多。越准越容易被误用。

所以这里把边界钉死：
  1. 定位包里不许出现 RelativeTargetPose / 视觉话题的订阅；
  2. 定位包不许发布 TF（TF 只能由配准器 + robot_state_publisher 产生）；
  3. 健康状态的唯一来源是里程计 + 配准证据。
"""

from __future__ import annotations

import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[2]
LOCALIZATION = ROOT / "nvwa_br/nvwa_br_localization"

# 只关心我们自己写的定位包；上游 vendor 包不在本约束范围内（也不该改）。
OUR_PACKAGES = ("nvwa_localization_watchdog", "nvwa_localization_health")

# 任何"相对观测"类的消息/话题都不该出现在定位链里。
FORBIDDEN_IN_LOCALIZATION = (
    "RelativeTargetPose",
    "relative_target_pose",
    "/br/vision/",
    "TagObservation",
    "tag_relative_poses",
    "apriltag",
    "MustikaPose",
    "CuboidPose",
)


def _sources(package: str) -> list[pathlib.Path]:
    root = LOCALIZATION / package
    files: list[pathlib.Path] = []
    for pattern in ("src/**/*.cpp", "src/**/*.hpp", "include/**/*.hpp"):
        files.extend(root.glob(pattern))
    return sorted(files)


def _strip_comments(text: str) -> str:
    """去掉注释，避免"注释里提到"被判成"代码里用了"。"""
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    return text


def test_localization_packages_do_not_consume_relative_pose() -> None:
    offenders: list[str] = []
    for package in OUR_PACKAGES:
        for path in _sources(package):
            code = _strip_comments(path.read_text(encoding="utf-8"))
            for token in FORBIDDEN_IN_LOCALIZATION:
                if token in code:
                    offenders.append(f"{path.relative_to(ROOT)}: {token}")
    assert not offenders, (
        "定位链里出现了相对观测/视觉话题，它们不是定位证据：\n  "
        + "\n  ".join(offenders)
    )


def test_localization_packages_do_not_publish_tf() -> None:
    """TF 只能由配准器与 robot_state_publisher 产生。

    定位包一旦自己发 TF，就等于在"我读到的位姿"之外又造了一个位姿来源，
    两者不一致时没人能判断哪个是真的。
    """
    offenders: list[str] = []
    for package in OUR_PACKAGES:
        for path in _sources(package):
            code = _strip_comments(path.read_text(encoding="utf-8"))
            for token in (
                "TransformBroadcaster",
                "StaticTransformBroadcaster",
                "sendTransform",
            ):
                if token in code:
                    offenders.append(f"{path.relative_to(ROOT)}: {token}")
    assert not offenders, "定位包不得发布 TF：\n  " + "\n  ".join(offenders)


def test_watchdog_state_comes_only_from_odometry_and_evidence() -> None:
    """健康状态的输入必须只有两路：里程计速度 + 配准证据。"""
    node = (LOCALIZATION / "nvwa_localization_watchdog/src/watchdog_node.cpp").read_text(
        encoding="utf-8"
    )
    code = _strip_comments(node)
    subscriptions = re.findall(r"create_subscription<([^>]+)>", code)
    types = {s.strip() for s in subscriptions}
    allowed = {
        "nav_msgs::msg::Odometry",
        "nvwa_interfaces::msg::RegistrationEvidence",
    }
    assert types <= allowed, (
        f"监视器订阅了预料之外的类型：{sorted(types - allowed)}。"
        "新增输入前请先确认它不是相对观测。"
    )


def test_aggregator_does_not_publish_global_pose_from_relative_sources() -> None:
    """聚合器只能发布 LocalizationHealth 与诊断，不得发布位姿。"""
    node = (
        LOCALIZATION / "nvwa_localization_health/src/health_aggregator_node.cpp"
    ).read_text(encoding="utf-8")
    code = _strip_comments(node)
    publishers = re.findall(r"create_publisher<([^>]+)>", code)
    types = {p.strip() for p in publishers}
    allowed = {
        "nvwa_interfaces::msg::LocalizationHealth",
        "diagnostic_msgs::msg::DiagnosticArray",
    }
    assert types <= allowed, f"聚合器发布了预料之外的类型：{sorted(types - allowed)}"


def test_relative_pose_boundary_is_documented() -> None:
    """规则写在代码里，也必须写在文档里，否则下一个人不知道有这条边界。"""
    doc = ROOT / "docs/lidar/A53_RELATIVE_POSE_BOUNDARY.md"
    assert doc.is_file(), "A53-04 的边界必须有文档，不能只存在于测试里"
    text = doc.read_text(encoding="utf-8")
    assert "不是定位证据" in text
    assert "移动" in text
