"""启动调试窗口（C++ 可执行文件 meic_vision_debug）。

它是**独立观察者**：只订阅、只渲染，不发布任何东西，也不碰世界状态表。
关掉它之后感知完全照常 —— 所以它可以随便开、随便关，不会影响任何判据。

为什么参数用 OpaqueFunction 拼
------------------------------
`synthetic` / `save` 是"给了开关才生效"的开关：如果无脑传 `--synthetic false`，
调试窗口会把字符串 "false" 当成"要开合成模式"（这类 CLI 开关最常见的坑）。
所以这里在启动期读一次 LaunchConfiguration，按值决定要不要把那两个开关放进 argv。

用法::

    ros2 launch nvwa_br_detector debug.launch.py                  # 订阅模式开窗（头部）
    ros2 launch nvwa_br_detector debug.launch.py mode:=wrist      # 只开腕部
    ros2 launch nvwa_br_detector debug.launch.py mode:=both       # 头+腕双路
    ros2 launch nvwa_br_detector debug.launch.py synthetic:=true  # 合成场景，不需要相机
    ros2 launch nvwa_br_detector debug.launch.py save:=/tmp/v.png # 存图后退出（无显示器/远程）
    # 单相机联调：只接一台相机时显式给话题，避免默认话题猜错。
    ros2 launch nvwa_br_detector debug.launch.py mode:=head head_rgb_topic:=/nuwa/camera_head/rgb \\
        head_depth_topic:=/nuwa/camera_head/depth head_info_topic:=/nuwa/camera_head/camera_info
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

#: 被当成"真"的取值。launch 参数是字符串，写 true/True/1 都应当算开。
_TRUTHY = {"1", "true", "yes", "on"}

#: 被当成"假"的取值（其余的一律按"没说"处理，不给开关）。
_FALSY = {"", "0", "false", "no", "off"}


def _make_node(context, *args, **kwargs):
    rgb_topic = LaunchConfiguration("rgb_topic").perform(context)
    depth_topic = LaunchConfiguration("depth_topic").perform(context)
    rate = LaunchConfiguration("rate").perform(context)
    window = LaunchConfiguration("window").perform(context)
    team = LaunchConfiguration("team").perform(context)
    mode = LaunchConfiguration("mode").perform(context)
    overlay = LaunchConfiguration("overlay").perform(context)
    head_rgb = LaunchConfiguration("head_rgb_topic").perform(context)
    head_depth = LaunchConfiguration("head_depth_topic").perform(context)
    head_info = LaunchConfiguration("head_info_topic").perform(context)
    wrist_rgb = LaunchConfiguration("wrist_rgb_topic").perform(context)
    wrist_depth = LaunchConfiguration("wrist_depth_topic").perform(context)
    wrist_info = LaunchConfiguration("wrist_info_topic").perform(context)
    synthetic = LaunchConfiguration("synthetic").perform(context).strip().lower()
    save = LaunchConfiguration("save").perform(context).strip()

    arguments = [
        "--rgb-topic", rgb_topic,
        "--depth-topic", depth_topic,
        "--rate", rate,
        "--window", window,
        "--team", team,
        "--mode", mode,
        "--overlay", overlay,
        "--head-rgb", head_rgb,
        "--head-depth", head_depth,
        "--head-info", head_info,
        "--wrist-rgb", wrist_rgb,
        "--wrist-depth", wrist_depth,
        "--wrist-info", wrist_info,
    ]
    if synthetic not in _FALSY:
        # 空串已在 _FALSY 里，所以只有明确给了非假值才加开关。
        arguments.append("--synthetic")
    if save:
        arguments.extend(["--save", save])

    return [
        Node(
            package="nvwa_br_detector",
            executable="meic_vision_debug",
            name="meic_vision_debug",
            output="screen",
            arguments=arguments,
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            "synthetic", default_value="false",
            description="用合成场景渲染（不需要相机、不需要感知节点在跑）",
        ),
        DeclareLaunchArgument(
            "save", default_value="",
            description="非空时把画面存成该路径的图片后退出（无显示器时用这个）",
        ),
        DeclareLaunchArgument("mode", default_value="head", description="相机模式 head|wrist|both"),
        DeclareLaunchArgument("overlay", default_value="overview",
                              description="叠加模式 overview|geometry|color|logo"),
        # 旧参数：头部彩色/深度（等价 --head-rgb/--head-depth）。
        DeclareLaunchArgument("rgb_topic", default_value="/nuwa/camera_head/rgb"),
        DeclareLaunchArgument("depth_topic", default_value="/nuwa/camera_head/depth"),
        # 头/腕各自三话题，默认与 vision.yaml 部署默认一致；留空则不传（走二进制默认）。
        DeclareLaunchArgument("head_rgb_topic", default_value="/nuwa/camera_head/rgb"),
        DeclareLaunchArgument("head_depth_topic", default_value="/nuwa/camera_head/depth"),
        DeclareLaunchArgument("head_info_topic", default_value="/nuwa/camera_head/color/camera_info"),
        DeclareLaunchArgument("wrist_rgb_topic", default_value="/nuwa/camera_wrist/rgb"),
        DeclareLaunchArgument("wrist_depth_topic", default_value="/nuwa/camera_wrist/depth"),
        DeclareLaunchArgument("wrist_info_topic", default_value="/nuwa/camera_wrist/color/camera_info"),
        DeclareLaunchArgument("rate", default_value="10.0", description="刷新频率 Hz"),
        DeclareLaunchArgument("window", default_value="MEIC vision debug", description="窗口标题"),
        DeclareLaunchArgument("team", default_value="red", description="顶部状态条显示的本队颜色"),
        OpaqueFunction(function=_make_node),
    ])
