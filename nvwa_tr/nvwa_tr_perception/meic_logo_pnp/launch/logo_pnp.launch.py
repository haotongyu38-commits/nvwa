"""logo_pnp 一键启动：USB 相机 + 感知节点 + 目标量发布。

短命令优先：
    ros2 launch meic_logo_pnp logo_pnp.launch.py                # 默认 USB 相机 /dev/video2
    ros2 launch meic_logo_pnp logo_pnp.launch.py camera:=0      # 笔记本内置相机
    ros2 launch meic_logo_pnp logo_pnp.launch.py show:=true     # 额外开 rqt_image_view 看画面
    ros2 launch meic_logo_pnp logo_pnp.launch.py use_tensorrt:=false   # 退回 CPU/onnx

所有数值参数都在 config/logo_ros_params.yaml，这里只放路径与开关。
"""
import os
import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_DIR = os.path.join(PKG_DIR, 'config')
CALIBRATION = os.path.join(CONFIG_DIR, 'camera_measured.yaml')


def resolve_vision_backend(use_tensorrt, cpu_fallback):
    """决定起**唯一**一个位姿节点，以及它用哪个后端。

    改造前 use_tensorrt（默认 true）与 cpu_fallback 各自独立，
    两个都打开就会同时起两个节点、抢同一个 /nuwa/logo/pose —— 位姿来回跳，
    而且 CPU 那个节点的名字多带了个 _cpu 后缀，跟 yaml 的 logo_pnp 段对不上，
    等于一条参数都没读到。这里把三件事定死：
      1) 后端只有一个：TensorRT 或 OpenCV(onnx)；
      2) 两个开关同时为真 = 配置错误，直接报出来，不做"谁优先"的猜测；
      3) 节点名恒为 logo_pnp，yaml 段才对得上。
    """
    trt = _as_bool(use_tensorrt)
    cpu = _as_bool(cpu_fallback)
    if trt and cpu:
        raise ValueError(
            'use_tensorrt:=true 与 cpu_fallback:=true 不能同时成立：'
            '那样会起两个位姿节点抢同一个 /nuwa/logo/pose。'
            '要退回 CPU 请显式传 use_tensorrt:=false')
    return 'opencv' if cpu or not trt else 'tensorrt'


def _as_bool(value):
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def calibration_size(path=CALIBRATION):
    """相机采集尺寸必须跟标定文件一致，否则内参对不上，节点会拒帧。

    这里直接从标定文件读，而不是再写一份 —— 两份数字迟早会不一致。
    """
    try:
        with open(path, encoding='utf-8') as handle:
            text = handle.read()
        width = re.search(r'image_width\s*:\s*(\d+)', text).group(1)
        height = re.search(r'image_height\s*:\s*(\d+)', text).group(1)
        return width, height
    except (OSError, AttributeError):
        return '1280', '960'
TENSORRT_ROOT = '/usr/local/TensorRT-10.13.2.6'
MODEL_DIR = '/data/workspace/models/logo'


def generate_launch_description():
    camera = LaunchConfiguration('camera')
    show = LaunchConfiguration('show')
    use_trt = LaunchConfiguration('use_tensorrt')
    use_cam = LaunchConfiguration('start_camera')
    image_topic = LaunchConfiguration('image_topic')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    namespace = LaunchConfiguration('camera_ns')

    env = [
        SetEnvironmentVariable('TENSORRT_ROOT', TENSORRT_ROOT),
        SetEnvironmentVariable(
            'LD_LIBRARY_PATH',
            f'{TENSORRT_ROOT}/lib:' + '/opt/ros/humble/lib'),
    ]

    capture_width, capture_height = calibration_size()
    # USB 相机发布 {ns}/rgb 与 {ns}/camera_info；分辨率取自 camera_measured.yaml，
    # 采集尺寸和标定尺寸必须是同一个数，否则内参直接失效。
    camera_pub = Node(
        package='meic_logo_pnp',
        executable='usb_camera_pub.py',
        name='usb_camera_pub',
        output='screen',
        arguments=['--device', camera, '--width', capture_width,
                   '--height', capture_height, '--ns', namespace],
        condition=IfCondition(use_cam),
    )

    params = [os.path.join(CONFIG_DIR, 'logo_ros_params.yaml')]

    def vision_node(context):
        backend = resolve_vision_backend(
            use_trt.perform(context), LaunchConfiguration('cpu_fallback').perform(context))
        engine = 'best.engine' if backend == 'tensorrt' else 'best.onnx'
        return [Node(
            package='meic_logo_pnp',
            executable='logo_pnp_node',
            # 节点名恒为 logo_pnp：yaml 的 logo_pnp 段才会生效
            name='logo_pnp',
            output='screen',
            parameters=params + [{
                'camera_file': CALIBRATION,
                'model_path': os.path.join(MODEL_DIR, engine),
                'backend': backend,
                'logo_model': os.path.join(CONFIG_DIR, 'paperlogo_small.yaml'),
                'image_topic': image_topic,
                'camera_info_topic': camera_info_topic,
            }],
            remappings=[('~/pose', '/nuwa/logo/pose')],
        )]

    target = Node(
        package='meic_logo_pnp',
        executable='logo_target_pub.py',
        name='logo_target_pub',
        output='screen',
        parameters=params,
    )

    viewer = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='logo_view',
        arguments=['/logo_pnp/annotated'],
        condition=IfCondition(show),
    )

    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='auto',
                              description='相机设备号：2=USB 相机，0=内置摄像头'),
        DeclareLaunchArgument('start_camera', default_value='true',
                              description='是否由本 launch 起 USB 相机发布节点'),
        DeclareLaunchArgument('camera_ns', default_value='/nuwa/camera_head'),
        DeclareLaunchArgument('show', default_value='false',
                              description='额外打开 rqt_image_view 看标注画面'),
        DeclareLaunchArgument('use_tensorrt', default_value='true',
                              description='true=TensorRT 引擎；false=OpenCV/onnx（CPU）'),
        DeclareLaunchArgument('cpu_fallback', default_value='false',
                              description='兼容旧命令：等价于 use_tensorrt:=false；'
                                          '与 use_tensorrt:=true 同时给出会报错'),
        DeclareLaunchArgument('image_topic', default_value='/nuwa/camera_head/rgb'),
        DeclareLaunchArgument('camera_info_topic',
                              default_value='/nuwa/camera_head/camera_info'),
        *env,
        camera_pub,
        OpaqueFunction(function=vision_node),
        target,
        viewer,
    ])
