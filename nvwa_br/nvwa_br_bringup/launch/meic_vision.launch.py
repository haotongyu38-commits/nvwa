"""女娲补天 BR 视觉栈 —— 一键启动（**只启动感知节点**）。

为什么 launch 里只起感知节点：如果这里同时起了导航或动作节点，
"视觉其实在驱动动作"这件事就看不出来了，职责边界会被慢慢侵蚀。
动作链的启动归行为树/主 launch 管。

用法::
    ros2 launch nvwa_br_bringup meic_vision.launch.py team:=red
    ros2 launch nvwa_br_bringup meic_vision.launch.py team:=blue odom_topic:=/br/odom
    ros2 launch nvwa_br_bringup meic_vision.launch.py publish_json:=true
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
            description="参数文件；规则常量不在这里（在 nvwa_facts/rules.py，带条号）",
        ),
        DeclareLaunchArgument("team", default_value="red", description="本队颜色 red|blue"),
        DeclareLaunchArgument(
            "odom_topic", default_value="/nuwa/br/odometry",
            description="里程计：视觉据此**自己**判定'已静止多久'（I1），不接受上层自报",
        ),
        # 输入形态：默认走深度图（比 PointCloud2 快约 700 倍，且与彩色图天然同帧同系）
        DeclareLaunchArgument("use_depth_image", default_value="true",
                              description="true=深度图反投影（推荐）；false=PointCloud2 回退"),
        DeclareLaunchArgument("head_rgb_topic", default_value="/nuwa/camera_head/rgb"),
        DeclareLaunchArgument("head_depth_topic", default_value="/nuwa/camera_head/depth"),
        DeclareLaunchArgument("head_info_topic", default_value="/nuwa/camera_head/camera_info"),
        # 相机帧名覆盖：留空 = 用 vision.yaml 的 frames.*。
        # 换相机时必须覆盖，否则 pipeline 的帧名断言会整帧拒绝（世界状态永远 UNKNOWN）。
        # 例：Azure Kinect 发 rgb_camera_link -> head_frame:=rgb_camera_link
        DeclareLaunchArgument("head_frame", default_value="",
                              description="头部相机 frame_id 覆盖（空=用配置）"),
        DeclareLaunchArgument("wrist_frame", default_value="",
                              description="腕部相机 frame_id 覆盖（空=用配置）"),
        DeclareLaunchArgument("base_frame", default_value="",
                              description="机器人基座 frame_id 覆盖（空=用配置）"),
        DeclareLaunchArgument("publish_json", default_value="false",
                              description="是否额外发 *_json 调试旁路话题（默认关闭，契约走自定义消息）"),
        DeclareLaunchArgument("scan_idle_hz", default_value="5.0", description="空闲扫描频率"),
        DeclareLaunchArgument("scan_boost_hz", default_value="20.0", description="被请求时的扫描频率"),
        Node(
            package="nvwa_br_detector",
            executable="meic_vision_node",
            name="meic_vision_node",
            output="screen",
            parameters=[{
                "config_path": LaunchConfiguration("config_path"),
                "team": LaunchConfiguration("team"),
                "odom_topic": LaunchConfiguration("odom_topic"),
                "use_depth_image": ParameterValue(LaunchConfiguration("use_depth_image"), value_type=bool),
                "head_rgb_topic": LaunchConfiguration("head_rgb_topic"),
                "head_depth_topic": LaunchConfiguration("head_depth_topic"),
                "head_info_topic": LaunchConfiguration("head_info_topic"),
                "head_frame": LaunchConfiguration("head_frame"),
                "wrist_frame": LaunchConfiguration("wrist_frame"),
                "base_frame": LaunchConfiguration("base_frame"),
                "publish_json": ParameterValue(LaunchConfiguration("publish_json"), value_type=bool),
                "scan_idle_hz": LaunchConfiguration("scan_idle_hz"),
                "scan_boost_hz": LaunchConfiguration("scan_boost_hz"),
            }],
        ),
    ])
