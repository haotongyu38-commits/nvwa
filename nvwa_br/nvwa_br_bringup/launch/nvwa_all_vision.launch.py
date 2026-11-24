"""NVWA unified *read-only* perception bringup for Azure Kinect + Block + Logo + Stone.

One camera driver, one existing MEIC debug GUI, separate perception processes.
No USB camera duplication, no autonomous robot control. Missing model fails fast.

Example (replace paths with actual exports):
 ros2 launch nvwa_br_bringup nvwa_all_vision.launch.py \\
   camera_only_preview:=true \\
   logo_model_path:=/data/workspace/models/logo/best.onnx \\
   stone_model_path:=/data/workspace/models/stone/best.onnx \\
   stone_sha256:=<actual sha256>
"""
import hashlib
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _true(s):
    return str(s).strip().lower() in ('1', 'true', 'yes', 'on')


def _file(path, label, extensions=None):
    if not path:
        raise RuntimeError(f'{label} 未设置。请传 {label}:=/绝对路径/模型；不允许虚假推理。')
    p = Path(path).expanduser()
    if not p.is_absolute() or not p.is_file():
        raise RuntimeError(f'{label} 不是存在的绝对文件路径: {path}')
    if extensions and p.suffix.lower() not in extensions:
        raise RuntimeError(f'{label} 文件类型不正确: {p.suffix}, 需要 {extensions}')
    return str(p)


def _start(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    camera_only = _true(get('camera_only_preview'))
    do_logo, do_stone = _true(get('logo')), _true(get('stone'))
    start_driver = _true(get('start_driver'))
    head_frame = get('head_frame')
    base_frame = get('base_frame')
    if camera_only and (head_frame != base_frame or not head_frame.endswith('camera_link')):
        raise RuntimeError('CAMERA_ONLY 模式要求 base_frame=head_frame=rgb_camera_link')
    if _true(get('auto_scan')) and not camera_only:
        raise RuntimeError('auto_scan 只允许 CAMERA_ONLY 台架；正式机器人由行为树发请求。')
    if not start_driver:
        print('[NVWA] start_driver=false: 只能使用已经存在且话题一致的 Azure Kinect。')

    meic_share = get_package_share_directory('nvwa_br_bringup')
    inner = os.path.join(meic_share, 'launch', 'real_kinect.launch.py')
    if not Path(inner).is_file():
        raise RuntimeError('未找到 real_kinect.launch.py；先重新 build bringup 包')

    real_args = {
        'start_driver': get('start_driver'), 'vision': 'true',
        'debug': get('debug'), 'stone': 'false',  # Stone inference starts ONLY below.
        'stone_input_enabled': 'false' if camera_only else str(do_stone).lower(),
        'stone_sha256': get('stone_sha256'),
        'stone_calibrated': 'false' if camera_only else get('stone_calibrated'),
        'stone_domain_validated': 'false' if camera_only else get('stone_domain_validated'),
        'camera_only_preview': str(camera_only).lower(),
        'team': get('team'), 'fps': get('fps'), 'dds_shm': get('dds_shm'),
        'base_frame': base_frame, 'head_frame': head_frame,
        'rgb_topic': get('rgb_topic'), 'depth_topic': get('depth_topic'),
        'info_topic': get('info_topic'), 'debug_rate': get('debug_rate'),
    }
    actions = [LogInfo(msg='[NVWA] Unified launch: one Kinect; Block + optional Logo/Stone; no controller'),
               IncludeLaunchDescription(PythonLaunchDescriptionSource(inner),
                                        launch_arguments=real_args.items())]

    if do_logo:
        model = _file(get('logo_model_path'), 'logo_model_path', {'.onnx', '.engine'})
        backend = get('logo_backend').lower()
        if backend not in ('opencv', 'tensorrt'):
            raise RuntimeError('logo_backend 必须是 opencv 或 tensorrt')
        if (backend == 'opencv') != model.endswith('.onnx'):
            raise RuntimeError('Logo 模型后缀与后端不匹配：opencv=.onnx; tensorrt=.engine')
        logo_share = get_package_share_directory('meic_logo_pnp')
        logo_sheet = get('logo_sheet') or os.path.join(logo_share, 'config', 'paperlogo_small.yaml')
        logo_sheet = _file(logo_sheet, 'logo_sheet', {'.yaml', '.yml'})
        config_file = os.path.join(logo_share, 'config', 'logo_ros_params.yaml')
        # camera_file intentionally empty: use Kinect's native 1280x720 CameraInfo,
        # not 1280x960 calibration from the independent USB-camera launch.
        actions.append(Node(package='meic_logo_pnp', executable='logo_pnp_node',
                            name='logo_pnp', output='screen',
                            parameters=[config_file, {
                                'camera_file': '', 'model_path': model,
                                'backend': backend, 'logo_model': logo_sheet,
                                'image_topic': get('rgb_topic'),
                                'camera_info_topic': get('info_topic'),
                                'pose_topic': '/nuwa/logo/pose',
                                'roi_refine': False,
                            }]))
        actions.append(LogInfo(msg='[NVWA] Logo: 9-point PnP, CameraInfo from Kinect; NO PID/control'))

    if do_stone:
        model = _file(get('stone_model_path'), 'stone_model_path', {'.onnx'})
        digest = get('stone_sha256').lower().strip()
        if len(digest) != 64 or any(ch not in '0123456789abcdef' for ch in digest):
            raise RuntimeError('stone_sha256 必须是 64 位真实 SHA256（不要省略）。')
        hash_now = hashlib.sha256(Path(model).read_bytes()).hexdigest()
        if hash_now != digest:
            raise RuntimeError(f'STONE_MODEL_SHA_MISMATCH expected={digest} actual={hash_now}')
        actions.append(Node(package='nvwa_tr_stone', executable='stone_node',
                            name='stone_detector', output='screen',
                            parameters=[{
                                'image_topic': get('rgb_topic'),
                                'camera_id': 'head', 'model_path': model,
                                'model_sha256': digest,
                                'backend': get('stone_backend'),
                                'confidence': float(get('stone_confidence')),
                                'max_infer_hz': float(get('stone_max_infer_hz')),
                            }]))
        if camera_only:
            actions.append(Node(package='nvwa_tr_stone', executable='stone_camera_preview',
                                name='stone_camera_preview', output='screen', parameters=[{
                                    'depth_topic': get('depth_topic'),
                                    'info_topic': get('info_topic'),
                                    'sync_tolerance_s': 0.060,
                                }]))
        actions.append(LogInfo(msg='[NVWA] Stone: YOLO 2D + (camera-only preview sphere / formal STONE_TRANSFER on request)'))

    actions.append(Node(package='nvwa_br_bringup', executable='nvwa_vision_status',
                        name='nvwa_vision_status', output='screen', parameters=[{
                            'camera_only_preview': camera_only,
                            'logo_enabled': do_logo, 'stone_enabled': do_stone,
                            'status_ttl_s': 0.75,
                        }]))
    if camera_only and _true(get('auto_scan')):
        actions.append(Node(package='nvwa_br_bringup', executable='nvwa_auto_scan',
                            name='nvwa_bench_scanner', output='screen',
                            parameters=[{'rate_hz': float(get('auto_scan_hz')),
                                         'zone': 'transfer_01'}]))
    return actions


def generate_launch_description():
    args = [
        ('start_driver', 'true', 'Start one Azure Kinect driver only'),
        ('camera_only_preview', 'true', 'Bench geometry preview, NO robot facts'),
        ('auto_scan', 'true', 'Bench-only periodic TRANSFER request'),
        ('auto_scan_hz', '2.0', 'Auto TRANSFER rate; 0.2..2Hz'),
        ('debug', 'true', 'One main MEIC debug window'),
        ('debug_rate', '5', 'GUI refresh Hz'),
        ('team', 'red', 'red or blue'),
        ('fps', '15', 'Azure Kinect FPS'),
        ('dds_shm', 'true', 'FastDDS large-frame SHM'),
        ('base_frame', 'rgb_camera_link', 'Bench base=head; robot set base_link or leave empty'),
        ('head_frame', 'rgb_camera_link', 'Kinect RGB optical frame'),
        ('rgb_topic', '/rgb/image_raw', 'Raw RGB topic'),
        ('depth_topic', '/depth_to_rgb/image_raw', 'RGB-registered depth'),
        ('info_topic', '/rgb/camera_info', 'Kinect camera info'),
        ('logo', 'true', 'Enable logo 9-kpt PnP'),
        ('logo_model_path', '', 'ABS path to trained YOLO Pose best.onnx/engine'),
        ('logo_backend', 'opencv', 'opencv=onnx, tensorrt=engine'),
        ('logo_sheet', '', 'Measured small/big logo 9-point physical YAML'),
        ('stone', 'true', 'Enable stone YOLO 2D and location preview'),
        ('stone_model_path', '', 'ABS path to verified stone ONNX'),
        ('stone_sha256', '', 'Actual SHA256 of stone model'),
        ('stone_backend', 'cpu', 'cpu or tensorrt (ORT provider)'),
        ('stone_confidence', '0.5', 'Stone detection conf'),
        ('stone_max_infer_hz', '3.0', 'Upper bound inference load'),
        ('stone_calibrated', 'false', 'Robot mode only: formal calibration gate'),
        ('stone_domain_validated', 'false', 'Robot mode only: domain validation gate'),
    ]
    return LaunchDescription([*(DeclareLaunchArgument(n, default_value=v, description=d)
                               for n,v,d in args),
                              OpaqueFunction(function=_start)])
