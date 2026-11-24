"""分层是编译期约束：纯算法层（nvwa_common）不许出现任何 ROS 头文件。

为什么用测试而不是 code review：`#include "rclcpp/rclcpp.hpp"` 混进纯库后，
代码仍然能编译（ROS 装了）、测试仍然能过，但"这个包可以在没有 ROS 的机器上跑"
这个能力就已经没了 —— 只有机械检查能在退化发生的那一刻拦住它。
"""
from __future__ import annotations

import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
PURE_LAYER = REPO / "nvwa_common"

FORBIDDEN = re.compile(
    r'#\s*include\s*[<"]('
    r"rclcpp|rclcpp_action|rclcpp_lifecycle|rclpy|tf2|tf2_ros|cv_bridge|image_transport|"
    r"sensor_msgs|geometry_msgs|nav2|nav_msgs|std_msgs|action_msgs|builtin_interfaces|"
    r"behaviortree_cpp_v3|message_filters"
    r')[/>"]'
)


def test_pure_layer_has_no_ros_headers() -> None:
    offenders: list[str] = []
    for path in PURE_LAYER.rglob("*"):
        if path.suffix not in {".hpp", ".h", ".cpp", ".cc"} or not path.is_file():
            continue
        for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
            if FORBIDDEN.search(line):
                offenders.append(f"{path.relative_to(REPO)}:{number}: {line.strip()}")
    assert not offenders, "纯算法层出现了 ROS 依赖：\n" + "\n".join(offenders)
