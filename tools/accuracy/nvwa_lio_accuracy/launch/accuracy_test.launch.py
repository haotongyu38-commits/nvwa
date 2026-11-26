"""启动精度测试或路径打印。

    # 精度测试（方法由 YAML 决定，也可用 method:= 覆盖）
    ros2 launch nvwa_lio_accuracy accuracy_test.launch.py
    ros2 launch nvwa_lio_accuracy accuracy_test.launch.py method:=rotation

    # 只跑路径打印（建完图、Nav2 起来以后）
    ros2 launch nvwa_lio_accuracy accuracy_test.launch.py mode:=plan

    # 两个一起
    ros2 launch nvwa_lio_accuracy accuracy_test.launch.py mode:=both

配置默认读 share/nvwa_lio_accuracy/config/accuracy_test.yaml。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build(context):
    config = os.path.join(
        get_package_share_directory("nvwa_lio_accuracy"),
        "config", "accuracy_test.yaml")

    mode = LaunchConfiguration("mode").perform(context).strip().lower()
    if mode not in ("accuracy", "plan", "both"):
        raise RuntimeError(
            f"mode={mode!r} 不支持，只能是 accuracy | plan | both")

    actions = []

    if mode in ("accuracy", "both"):
        actions.append(Node(
            package="nvwa_lio_accuracy",
            executable="accuracy_test",
            name="accuracy_test",
            output="screen",
            # 先加载 YAML，再叠命令行覆盖；后写的那份优先。
            parameters=[
                config,
                {
                    "method": LaunchConfiguration("method"),
                    "odom_topic": LaunchConfiguration("odom_topic"),
                    "ground_truth_length_m": LaunchConfiguration(
                        "ground_truth_length_m"),
                    "ground_truth_yaw_deg": LaunchConfiguration(
                        "ground_truth_yaw_deg"),
                    "output_csv": LaunchConfiguration("output_csv"),
                },
            ],
            # 要读键盘，必须给真终端
            emulate_tty=True,
        ))

    if mode in ("plan", "both"):
        actions.append(Node(
            package="nvwa_lio_accuracy",
            executable="plan_printer",
            name="plan_printer",
            output="screen",
            parameters=[config, {
                "plan_topic": LaunchConfiguration("plan_topic"),
            }],
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "mode", default_value="accuracy",
            description="accuracy = 精度测试；plan = 打印 Nav2 路径；both = 两个都起"),
        DeclareLaunchArgument(
            "method", default_value="linear",
            description="linear | loop | rotation"),
        DeclareLaunchArgument(
            "odom_topic", default_value="/odometry",
            description="里程计话题；想看 Point-LIO 直出用 /aft_mapped_to_init"),
        DeclareLaunchArgument(
            "ground_truth_length_m", default_value="0.0",
            description="直线法真值（卷尺量出的米数）；0 = 未提供"),
        DeclareLaunchArgument(
            "ground_truth_yaw_deg", default_value="360.0",
            description="旋转法真值（度）"),
        DeclareLaunchArgument(
            "output_csv", default_value="",
            description="可选：把原始轨迹存成 CSV"),
        DeclareLaunchArgument(
            "plan_topic", default_value="/plan",
            description="Nav2 全局路径话题"),
        OpaqueFunction(function=_build),
    ])
