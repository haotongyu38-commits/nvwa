#!/usr/bin/env python3
"""给 RViz 补全机器人模型：为 URDF 里的**可动关节**发布占位零位 joint_states。

为什么需要这个节点
------------------
本仓库用的 pb2025 哨兵车 URDF 里有 7 个 `revolute` 关节：

    4 个轮子  front_left_wheel_joint / front_right_wheel_joint
             rear_left_wheel_joint  / rear_right_wheel_joint
    gimbal_yaw_odom_joint / gimbal_yaw_joint / gimbal_pitch_joint

`robot_state_publisher` 只为**固定**关节发 `/tf_static`；可动关节的 TF
必须由 `/joint_states` 驱动。实车没有关节角测量，于是这 7 个 link 永远没有
TF，RViz 的 RobotModel 就不画它们——表现为"车不完整，有部分零件没显示"。
`front_industrial_camera` 挂在 `gimbal_pitch` 下面就跟着一起消失。

本节点只做一件事：把这些可动关节按 0 位持续发布，让模型完整。

**这些不是测量值。**
    这里发布的 0 位只是为了让 RViz 有得画，不代表云台真的在零位。
    任何依赖真实关节角的功能都不能拿这条数据当真值。

**为什么不会污染里程计**
    雷达 `front_mid360` 挂在 `chassis` 上，`chassis` 到 `base_footprint`
    是 fixed 关节，整条链与上面这 7 个可动关节无关。
    `tests/layering/test_lidar_tf_chain.py` 把这个不变量钉住了：
    一旦有人把雷达挪到云台上，那条测试会失败。
"""

import sys

from rclpy.node import Node
import rclpy
from sensor_msgs.msg import JointState

import xml.etree.ElementTree as ET


# 不是 fixed 的都算可动关节——URDF 里就是这几种
_MOVABLE = {"revolute", "continuous", "prismatic", "floating", "planar"}


def movable_joint_names(urdf_xml: str) -> list:
    """从 URDF 文本里取出所有可动关节的名字。"""
    root = ET.fromstring(urdf_xml)
    names = []
    for joint in root.findall("joint"):
        if joint.get("type") in _MOVABLE:
            name = joint.get("name")
            if name:
                names.append(name)
    return names


class VisualJointStatePublisher(Node):
    def __init__(self):
        super().__init__("nvwa_visual_joint_state_publisher")

        self.declare_parameter("robot_description", "")
        self.declare_parameter("rate_hz", 10.0)

        urdf = str(self.get_parameter("robot_description").value)
        if not urdf.strip():
            raise RuntimeError(
                "参数 robot_description 为空：没有 URDF 就不知道该发哪些关节")

        try:
            self.joint_names = movable_joint_names(urdf)
        except ET.ParseError as exc:
            raise RuntimeError(f"robot_description 不是合法 XML: {exc}") from exc

        if not self.joint_names:
            # 全固定模型不需要补 TF，安静退出而不是空转发空消息
            self.get_logger().info(
                "URDF 里没有可动关节，忽略本节点（模型本来就完整）")
            raise SystemExit(0)

        rate = float(self.get_parameter("rate_hz").value)
        if not (rate > 0.0):
            raise RuntimeError(f"rate_hz={rate} 不合法")

        self.publisher = self.create_publisher(JointState, "joint_states", 10)
        self.timer = self.create_timer(1.0 / rate, self._tick)

        # 注意：rclpy 的 logger 不支持 printf 风格的额外参数，必须自己拼串。
        self.get_logger().warning(
            "为 RViz 补全模型：正在发布 %d 个可动关节的**占位零位** "
            "joint_states（不是实测关节角）：%s"
            % (len(self.joint_names), ", ".join(self.joint_names)))
        self.get_logger().warning(
            "里程计不受影响：front_mid360 经 chassis 走 fixed 链，"
            "与本节点发布的关节无关。")

    def _tick(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(self.joint_names)
        message.position = [0.0] * len(self.joint_names)
        message.velocity = [0.0] * len(self.joint_names)
        message.effort = [0.0] * len(self.joint_names)
        self.publisher.publish(message)


def main(argv=None) -> int:
    rclpy.init(args=argv)
    node = None
    try:
        node = VisualJointStatePublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
