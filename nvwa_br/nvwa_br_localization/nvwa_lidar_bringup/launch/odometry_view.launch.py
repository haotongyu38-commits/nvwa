"""一条命令把雷达里程计跑起来，并打开 RViz 可视化。

为什么需要它
------------
`br_lidar_odometry.launch.py` 只负责算，不负责看。调里程计（尤其是判断
点云跟不跟得上、有没有跑飞）必须同时看到三样东西：

    /registered_scan   配准后的点云          —— 看有没有跟丢、有没有重影
    /odometry          里程计位姿             —— 看车在不在动、方向对不对
    TF                 odom → base_footprint  —— 看坐标链有没有断

本文件只是把 `br_lidar_odometry.launch.py` 和 RViz 组合起来，
**不改变它的任何行为**，也不改 vendored 的 point_lio。

用法
----
    # 实车（默认开 RViz）
    ros2 launch nvwa_lidar_bringup odometry_view.launch.py

    # 只要计算，不要 RViz
    ros2 launch nvwa_lidar_bringup odometry_view.launch.py rviz:=false

    # 没有实车，用合成数据验证链路
    ros2 launch nvwa_lidar_bringup odometry_view.launch.py use_sim_feed:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _truthy(value: str) -> bool:
    return value.strip().lower() in ("true", "1", "yes")


def _build(context) -> list:
    share = get_package_share_directory("nvwa_lidar_bringup")
    actions = []

    odometry_launch = os.path.join(share, "launch", "br_lidar_odometry.launch.py")
    if not os.path.exists(odometry_launch):
        raise RuntimeError(
            f"找不到里程计 launch: {odometry_launch}\n"
            f"说明 launch/ 目录没有随包安装。")

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(odometry_launch),
        launch_arguments={
            "use_sim_feed": LaunchConfiguration("use_sim_feed"),
            "lidar_frame": LaunchConfiguration("lidar_frame"),
            "base_frame": LaunchConfiguration("base_frame"),
            "odom_frame": LaunchConfiguration("odom_frame"),
        }.items(),
    ))

    if not _truthy(LaunchConfiguration("rviz").perform(context)):
        actions.append(LogInfo(msg="[NVWA] rviz:=false，只算不看"))
        return actions

    rviz_config = os.path.join(share, "rviz", "lidar_odometry.rviz")
    if not os.path.exists(rviz_config):
        # 不硬失败：看不到图比算不出里程计轻得多，但必须说清楚原因。
        actions.append(LogInfo(msg=(
            f"[NVWA] ⚠ 找不到 RViz 配置 {rviz_config}，跳过可视化。"
            f"检查 CMakeLists.txt 是否安装了 rviz/ 目录。")))
        return actions

    actions.append(Node(
        package="rviz2",
        executable="rviz2",
        name="nvwa_odometry_rviz",
        output="screen",
        arguments=["-d", rviz_config],
        # RViz 崩了不该把里程计一起带走
        respawn=False,
    ))
    actions.append(LogInfo(msg=(
        "[NVWA] RViz 已加载 nvwa 里程计视图："
        "白点=配准点云，橙点=原始雷达，红轴=里程计位姿。"
        "如果点云不动或位姿不跟随，先看 /odometry 有没有 10 Hz。")))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="true = 同时打开 RViz 可视化"),
        DeclareLaunchArgument(
            "use_sim_feed", default_value="false",
            description="true = 用合成雷达数据（没有实车时验证链路）"),
        DeclareLaunchArgument(
            "lidar_frame", default_value="front_mid360",
            description="上游 URDF 里的雷达 link 名，不要改成 livox_frame"),
        DeclareLaunchArgument("base_frame", default_value="base_footprint"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        OpaqueFunction(function=_build),
    ])
