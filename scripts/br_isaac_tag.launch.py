"""B53-01: reuse the user's Isaac ROS CUDA AprilTag component on BR images.

Opt-in standalone launch, intentionally no camera drivers, CSV mapping, sender,
TR transport or actuation. Use an already synchronized/calibrated image pair.
"""
import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    image, info, detections = (arg(x) for x in
                               ('image_topic', 'camera_info_topic', 'detections_topic'))
    if not all(t.startswith('/br/') for t in (image, info, detections)):
        raise ValueError('all topics must be explicit local BR topics')
    if len({image, info, detections}) != 3:
        raise ValueError('image, camera_info and detection topics must differ')
    size = float(arg('tag_size_m'))
    max_tags, tile_size = int(arg('max_tags')), int(arg('tile_size'))
    if not math.isfinite(size) or size <= 0 or max_tags <= 0 or tile_size <= 0:
        raise ValueError('measured positive tag size, max_tags and tile_size required')
    camera_id = arg('camera_id')
    if not camera_id or not camera_id.isascii() or not camera_id.isidentifier():
        raise ValueError('camera_id must be a valid ASCII identifier')
    family = arg('tag_family')
    if not family:
        raise ValueError('tag_family required')
    detector = ComposableNode(
        package='isaac_ros_apriltag',
        plugin='nvidia::isaac_ros::apriltag::AprilTagNode',
        name='apriltag_cuda_' + camera_id,
        parameters=[{'size': size, 'max_tags': max_tags, 'tile_size': tile_size,
                     'tag_family': family, 'backends': 'CUDA'}],
        remappings=[('image', image), ('camera_info', info),
                    ('tag_detections', detections)],
    )
    return [ComposableNodeContainer(
        package='rclcpp_components',
        executable='component_container_mt',
        name='br_tag_cuda_' + camera_id,
        namespace='',
        composable_node_descriptions=[detector],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('image_topic', description='Existing BR image topic'),
        DeclareLaunchArgument('camera_info_topic', description='Matched BR CameraInfo'),
        DeclareLaunchArgument('tag_size_m', description='Measured black tag edge in metres'),
        DeclareLaunchArgument('camera_id', description='Unique BR camera identifier'),
        DeclareLaunchArgument('detections_topic', description='Native typed diagnostic output'),
        DeclareLaunchArgument('tag_family', default_value='tag36h11'),
        DeclareLaunchArgument('max_tags', default_value='8'),
        DeclareLaunchArgument('tile_size', default_value='4'),
        OpaqueFunction(function=setup),
    ])
