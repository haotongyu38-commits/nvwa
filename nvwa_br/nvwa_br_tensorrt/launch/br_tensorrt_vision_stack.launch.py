from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = LaunchConfiguration("params_file")
    mode = LaunchConfiguration("mode")
    actions = [
        DeclareLaunchArgument(
            "params_file",
            description="Filled BR TensorRT stack ROS parameter YAML; do not use the unedited template",
        ),
        DeclareLaunchArgument("mode", default_value="SURVEY"),
        DeclareLaunchArgument("check_model_only", default_value="false"),
        DeclareLaunchArgument("enable_router", default_value="true"),
        DeclareLaunchArgument("enable_pose", default_value="true"),
        DeclareLaunchArgument("enable_seg", default_value="false"),
        DeclareLaunchArgument("enable_led", default_value="false"),
        DeclareLaunchArgument("enable_logo", default_value="false"),
        DeclareLaunchArgument("enable_mustika", default_value="false"),
        Node(
            package="nvwa_br_tensorrt",
            executable="br_vision_mode_router",
            name="br_vision_mode_router",
            output="screen",
            parameters=[params, {"mode": mode}],
            condition=IfCondition(LaunchConfiguration("enable_router")),
        ),
        Node(
            package="nvwa_br_tensorrt",
            executable="br_tensorrt_pose",
            name="br_tensorrt_pose",
            output="screen",
            parameters=[params, {"check_model_only": ParameterValue(LaunchConfiguration("check_model_only"), value_type=bool)}],
            condition=IfCondition(LaunchConfiguration("enable_pose")),
        ),
        Node(
            package="nvwa_br_tensorrt",
            executable="br_tensorrt_seg",
            name="br_tensorrt_seg",
            output="screen",
            parameters=[params, {"check_model_only": ParameterValue(LaunchConfiguration("check_model_only"), value_type=bool)}],
            condition=IfCondition(LaunchConfiguration("enable_seg")),
        ),
        Node(
            package="nvwa_br_tensorrt",
            executable="br_tensorrt_led",
            name="br_tensorrt_led",
            output="screen",
            parameters=[params, {"check_model_only": ParameterValue(LaunchConfiguration("check_model_only"), value_type=bool)}],
            condition=IfCondition(LaunchConfiguration("enable_led")),
        ),
        Node(
            package="nvwa_br_tensorrt",
            executable="br_tensorrt_logo",
            name="br_tensorrt_logo",
            output="screen",
            parameters=[params, {"check_model_only": ParameterValue(LaunchConfiguration("check_model_only"), value_type=bool)}],
            condition=IfCondition(LaunchConfiguration("enable_logo")),
        ),
        Node(
            package="nvwa_br_tensorrt",
            executable="br_tensorrt_mustika",
            name="br_tensorrt_mustika",
            output="screen",
            parameters=[params, {"check_model_only": ParameterValue(LaunchConfiguration("check_model_only"), value_type=bool)}],
            condition=IfCondition(LaunchConfiguration("enable_mustika")),
        ),
    ]
    return LaunchDescription(actions)
