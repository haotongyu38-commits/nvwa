"""仿真联调用的启动文件（话题名对齐当前 Gazebo/MuJoCo 仿真）。

与 ``meic_vision.launch.py`` 的区别只有"话题名"和"是否假设有相机驱动"：

* 仿真提供 ``/nuwa/br/camera/image_raw``（彩色）与 ``/nuwa/br/camera/depth/image_raw``（深度），
  注意**深度是 Image 不是 PointCloud2** —— 正好对上本包的主路径（深度图反投影），
  不需要额外的点云桥；
* 仿真通常没有 ``/nuwa/br/odometry``，需要把 ``odom_topic`` 指到仿真实际发布的话题
  （例如 ``/nuwa/br/sim_ground_truth`` 或桥的 odom 话题）；
* ``map`` 帧在仿真里由定位节点提供；若还没有，``SLOT``/``HOLE``/``BALL`` 三个需要
  ``map->base_link`` 的算子会明确报"取不到 TF"而不是瞎猜。

用法::

    ros2 launch nvwa_br_bringup sim.launch.py
    ros2 launch nvwa_br_bringup sim.launch.py odom_topic:=/nuwa/br/odom team:=blue
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_path",
            default_value=PathJoinSubstitution([FindPackageShare("nvwa_br_bringup"), "config", "vision.yaml"]),
        ),
        DeclareLaunchArgument("team", default_value="red"),
        # 仿真里的里程计话题名与真机不同，必须能覆盖
        DeclareLaunchArgument("odom_topic", default_value="/nuwa/br/odometry"),
        # 仿真彩色/深度话题（见 docs/gazebo_1to1.md）
        DeclareLaunchArgument("head_rgb_topic", default_value="/nuwa/br/camera/image_raw"),
        DeclareLaunchArgument("head_depth_topic", default_value="/nuwa/br/camera/depth/image_raw"),
        DeclareLaunchArgument("head_info_topic", default_value="/nuwa/br/camera/camera_info"),
        DeclareLaunchArgument("wrist_rgb_topic", default_value="/nuwa/br/camera/image_raw"),
        DeclareLaunchArgument("wrist_depth_topic", default_value="/nuwa/br/camera/depth/image_raw"),
        DeclareLaunchArgument("wrist_info_topic", default_value="/nuwa/br/camera/camera_info"),
        DeclareLaunchArgument("publish_json", default_value="true",
                              description="仿真调试期建议开：JSON 旁路方便 rqt/脚本直接看"),
        Node(
            package="nvwa_br_detector",
            executable="meic_vision_node",
            name="meic_vision_node",
            output="screen",
            parameters=[{
                "config_path": LaunchConfiguration("config_path"),
                "team": LaunchConfiguration("team"),
                "odom_topic": LaunchConfiguration("odom_topic"),
                "head_rgb_topic": LaunchConfiguration("head_rgb_topic"),
                "head_depth_topic": LaunchConfiguration("head_depth_topic"),
                "head_info_topic": LaunchConfiguration("head_info_topic"),
                "wrist_rgb_topic": LaunchConfiguration("wrist_rgb_topic"),
                "wrist_depth_topic": LaunchConfiguration("wrist_depth_topic"),
                "wrist_info_topic": LaunchConfiguration("wrist_info_topic"),
                "use_depth_image": True,
                "publish_json": ParameterValue(LaunchConfiguration("publish_json"), value_type=bool),
            }],
        ),
    ])
