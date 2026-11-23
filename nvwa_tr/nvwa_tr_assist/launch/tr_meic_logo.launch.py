from launch import LaunchDescription
from launch_ros.actions import Node
def generate_launch_description():
    return LaunchDescription([
        Node(package="nvwa_tr_assist",executable="logo_pose",name="meic_logo_pose",
             output="screen",parameters=[{"logo_width_m":0.0,"logo_height_m":0.0,
             "min_confidence":0.8}])
    ])
