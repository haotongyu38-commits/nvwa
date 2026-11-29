"""球靶联合标定 —— 一键启动观测节点。

用法
----
    ros2 launch nvwa_sphere_calib sphere_calib.launch.py
    ros2 launch nvwa_sphere_calib sphere_calib.launch.py radius_m:=0.105 auto_capture:=true
    ros2 launch nvwa_sphere_calib sphere_calib.launch.py \\
        config_file:=/path/to/my_sensors.yaml output:=/tmp/obs.json

采集流程（推荐，人工确认每一次）
--------------------------------
1. 把球放在某处，**保持不动**，等三台传感器都稳定出数据；
2. 采集一次：  ros2 service call /sphere_calib_observer/capture std_srvs/srv/Trigger
3. 换位置，重复 —— 至少 3 次才可解，**建议 10~15 次**；
   摆放要**立体分布**（不同高度、不同远近），全部摆在同一平面上解不出完整旋转；
4. 落盘：      ros2 service call /sphere_calib_observer/save std_srvs/srv/Trigger
   （Ctrl-C 退出时也会自动落盘）
5. 求解：      ros2 run nvwa_sphere_calib sphere_calib_solve <json> --reference lidar
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("nvwa_sphere_calib")
    default_config = os.path.join(share, "config", "sphere_calib.yaml")

    args = [
        DeclareLaunchArgument(
            "config_file", default_value=default_config,
            description="传感器清单 YAML"),
        DeclareLaunchArgument(
            "radius_m", default_value="0.105",
            description="球半径（米）。五色石 210 mm → 0.105"),
        DeclareLaunchArgument(
            "output", default_value="sphere_calib_observations.json",
            description="观测落盘路径"),
        DeclareLaunchArgument(
            "auto_capture", default_value="false",
            description="自动采集（不推荐：误采会污染结果）"),
        DeclareLaunchArgument(
            "min_placements", default_value="10",
            description="建议的摆放次数下限，低于此值会告警"),
    ]

    observer = Node(
        package="nvwa_sphere_calib",
        executable="sphere_calib_observer",
        name="sphere_calib_observer",
        output="screen",
        parameters=[{
            "config_file": LaunchConfiguration("config_file"),
            "sphere_radius_m": LaunchConfiguration("radius_m"),
            "output_json": LaunchConfiguration("output"),
            "auto_capture": LaunchConfiguration("auto_capture"),
            "min_placements": LaunchConfiguration("min_placements"),
        }],
    )

    return LaunchDescription(args + [observer])
