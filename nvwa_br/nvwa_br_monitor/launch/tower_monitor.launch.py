from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("field_yaml",default_value=""),
        Node(package="nvwa_br_monitor",executable="tower_site_frames",
            name="tower_site_frames",output="screen",
            parameters=[{"field_yaml":LaunchConfiguration("field_yaml")}]),
        Node(package="nvwa_br_monitor",executable="tower_monitor",
            name="tower_monitor",output="screen",
            parameters=[{"required_confirmations":3,"min_confidence":0.8}])
    ])
