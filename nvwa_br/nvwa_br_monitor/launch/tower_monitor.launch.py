from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
    return LaunchDescription([Node(package="nvwa_br_monitor",executable="tower_monitor",
        name="tower_monitor",output="screen",parameters=[{"required_confirmations":3,"min_confidence":0.8}])])
