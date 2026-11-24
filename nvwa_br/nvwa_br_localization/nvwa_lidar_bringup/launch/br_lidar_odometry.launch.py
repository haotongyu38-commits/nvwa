"""BR 雷达里程计启动层（G1/G2 共用）。

链路：
    robot_state_publisher (URDF ← xmacro)   → TF: base_footprint→chassis→front_mid360
    [livox_ros_driver2 或 nvwa_lidar_sim_feed] → /livox/lidar + /livox/imu (frame=front_mid360)
    point_lio                                 → /aft_mapped_to_init + TF camera_init→aft_mapped
    loam_interface                            → /lidar_odometry + /registered_scan
    sensor_scan_generation                    → /odometry + /sensor_scan（导航消费）

帧名不是随便起的：`front_mid360` 来自上游 URDF（`chassis→front_mid360` 偏移
0.0496 0.0936 0.435），上游 nav2_params.yaml 里 `frame_id`/`lidar_frame` 也是它。
改成 livox_frame 会让整棵树断掉。

用法：
    ros2 launch nvwa_lidar_bringup br_lidar_odometry.launch.py use_sim_feed:=true
    ros2 launch nvwa_lidar_bringup br_lidar_odometry.launch.py \
        use_sim_feed:=false prior_pcd:=/abs/path/map.pcd init_pose:="[0.0,0.0,0.0]"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gen_robot_urdf import build_urdf  # noqa: E402


def _launch(context):
    lidar_frame = LaunchConfiguration("lidar_frame").perform(context)
    base_frame = LaunchConfiguration("base_frame").perform(context)
    world_frame = LaunchConfiguration("odom_frame").perform(context)
    use_sim_feed = LaunchConfiguration("use_sim_feed").perform(context).lower() == "true"
    use_prior = LaunchConfiguration("use_prior_pcd").perform(context).lower() == "true"
    prior_pcd = LaunchConfiguration("prior_pcd").perform(context)
    init_pose = LaunchConfiguration("init_pose").perform(context)

    urdf = build_urdf(LaunchConfiguration("robot_xmacro").perform(context))

    pointlio_share = get_package_share_directory("point_lio")
    cfg = LaunchConfiguration("pointlio_config").perform(context) or os.path.join(
        pointlio_share, "config", "mid360.yaml")

    actions = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": urdf, "use_sim_time": False}],
        ),
        # point_lio 的 lid_topic/imu_topic 是相对名（livox/lidar），这里显式 remap，
        # 保证无论节点在哪个 namespace 都订阅同一话题。
        Node(
            package="point_lio",
            executable="pointlio_mapping",
            name="pointlio_mapping",
            output="screen",
            parameters=[
                cfg,
                {
                    "common.lid_topic": "livox/lidar",
                    "common.imu_topic": "livox/imu",
                    "prior_pcd.enable": use_prior,
                    "prior_pcd.prior_pcd_map_path": prior_pcd,
                },
            ],
            remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        ),
        Node(
            package="loam_interface",
            executable="loam_interface_node",
            name="loam_interface",
            output="screen",
            parameters=[{
                "state_estimation_topic": "/aft_mapped_to_init",
                "registered_scan_topic": "/cloud_registered",
                "odom_frame": world_frame,
                "base_frame": base_frame,
                "lidar_frame": lidar_frame,
            }],
        ),
        Node(
            package="sensor_scan_generation",
            executable="sensor_scan_generation_node",
            name="sensor_scan_generation",
            output="screen",
            parameters=[{
                "lidar_frame": lidar_frame,
                "base_frame": base_frame,
                "robot_base_frame": base_frame,
            }],
        ),
    ]

    if use_sim_feed:
        # 无实车验证用：合成 CustomMsg + IMU，帧名必须与 URDF 一致（front_mid360）
        actions.append(Node(
            package="nvwa_lidar_sim_feed",
            executable="lidar_sim_feed",
            name="lidar_sim_feed",
            output="screen",
            parameters=[{"frame_id": lidar_frame}],
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_xmacro", default_value="pb2025_sentry_robot.sdf.xmacro"),
        DeclareLaunchArgument("lidar_frame", default_value="front_mid360",
                              description="上游 URDF 里的雷达 link 名，不要改成 livox_frame"),
        DeclareLaunchArgument("base_frame", default_value="base_footprint"),
        DeclareLaunchArgument("odom_frame", default_value="odom"),
        DeclareLaunchArgument("use_sim_feed", default_value="false",
                              description="true：不接实车，用合成雷达数据验证链路"),
        DeclareLaunchArgument("use_prior_pcd", default_value="false",
                              description="true：加载先验点云（G2 重定位）"),
        DeclareLaunchArgument("prior_pcd", default_value=""),
        DeclareLaunchArgument("init_pose", default_value="[0.0,0.0,0.0]"),
        DeclareLaunchArgument("pointlio_config", default_value=""),
        OpaqueFunction(function=_launch),
    ])
