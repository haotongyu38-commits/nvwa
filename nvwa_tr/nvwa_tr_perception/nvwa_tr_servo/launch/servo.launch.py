"""logo 视觉伺服启动文件。

两种用法：

1. 接真相机（需要模型 + 相机驱动已在跑）::

    ros2 launch nvwa_tr_servo servo.launch.py \
        model_path:=/path/to/logo_yolo.onnx serial_enabled:=true serial_device:=/dev/ttyUSB0

2. 无相机无模型的自检（闭环沙盘，验证 PID/话题/串口链路）::

    ros2 launch nvwa_tr_servo servo.launch.py mock:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config_path = PathJoinSubstitution([FindPackageShare("nvwa_tr_servo"), "config", "servo.yaml"])

    arguments = [
        DeclareLaunchArgument("config_path", default_value=config_path, description="servo.yaml 路径"),
        DeclareLaunchArgument("model_path", default_value="", description="ONNX 路径（留空用 yaml 里的）"),
        DeclareLaunchArgument("model_backend", default_value="", description="推理后端覆盖：tensorrt/auto/opencv"),
        DeclareLaunchArgument("model_device", default_value="", description="设备覆盖：gpu/cpu"),
        DeclareLaunchArgument("mock", default_value="false", description="闭环沙盘：无需相机与模型"),
        DeclareLaunchArgument("enable", default_value="true", description="总开关；false 时只发零速"),
        DeclareLaunchArgument("serial_enabled", default_value="false", description="是否写串口"),
        DeclareLaunchArgument("serial_device", default_value="", description="串口设备，如 /dev/ttyUSB0"),
    ]

    node = Node(
        package="nvwa_tr_servo",
        executable="logo_servo_node",
        name="logo_servo_node",
        output="screen",
        parameters=[{
            "config_path": LaunchConfiguration("config_path"),
            "model_path": LaunchConfiguration("model_path"),
            "model_backend": LaunchConfiguration("model_backend"),
            "model_device": LaunchConfiguration("model_device"),
            "mock": LaunchConfiguration("mock"),
            "enable": LaunchConfiguration("enable"),
            "serial_enabled": LaunchConfiguration("serial_enabled"),
            "serial_device": LaunchConfiguration("serial_device"),
        }],
    )

    return LaunchDescription(arguments + [node])
