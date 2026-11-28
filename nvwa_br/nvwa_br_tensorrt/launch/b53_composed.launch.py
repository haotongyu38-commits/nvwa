"""D455 and BoxPipeline in one ROS 2 Humble component container."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def setup(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)
    depth = get("enable_depth") == "1"
    camera = ComposableNode(
        package="realsense2_camera",
        plugin="realsense2_camera::RealSenseNodeFactory",
        name="wrist",
        namespace="/br",
        parameters=[{
            "enable_color": True,
            "rgb_camera.color_profile": "1280x720x30",
            "enable_depth": depth,
            "depth_module.depth_profile": "848x480x30",
            "enable_infra": False,
            "enable_infra1": False,
            "enable_infra2": False,
            "enable_gyro": False,
            "enable_accel": False,
            "enable_sync": depth,
            "align_depth.enable": depth,
        }],
        extra_arguments=[{"use_intra_process_comms": True}],
    )
    pipeline = ComposableNode(
        package="nvwa_br_tensorrt",
        plugin="BoxPipeline",
        name="br_tensorrt_box_pipeline",
        namespace="/",
        parameters=[{
            "image_topic": "/br/wrist/color/image_raw",
            "pose_engine_path": get("pose_engine_path"),
            "seg_engine_path": get("seg_engine_path"),
            "pose_confidence": 0.5,
            "seg_confidence": 0.5,
            "max_frame_age_s": 0.25,
            "preprocess_threads": int(get("preprocess_threads")),
            "publish_debug_image": False,
            "render_preview": get("render_preview") == "1",
            "depth_preview": depth and get("old_geometry") == "1",
            "preview_shm_path": get("preview_shm_path"),
        }],
        extra_arguments=[{"use_intra_process_comms": True}],
    )
    return [ComposableNodeContainer(
        name="b53_container",
        namespace="/",
        package="rclcpp_components",
        executable="component_container_mt",
        parameters=[{"thread_num": 4}],
        composable_node_descriptions=[camera, pipeline],
        output="screen",
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("pose_engine_path"),
        DeclareLaunchArgument("seg_engine_path"),
        DeclareLaunchArgument("enable_depth", default_value="0"),
        DeclareLaunchArgument("old_geometry", default_value="1"),
        DeclareLaunchArgument("preprocess_threads", default_value="4"),
        DeclareLaunchArgument("render_preview", default_value="1"),
        DeclareLaunchArgument("preview_shm_path", default_value=""),
        OpaqueFunction(function=setup),
    ])
