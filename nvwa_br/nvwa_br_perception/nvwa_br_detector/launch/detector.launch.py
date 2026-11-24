"""启动感知节点（C++ 可执行文件 meic_vision_node）。

为什么这个包也要有自己的 launch
-------------------------------
`nvwa_br_bringup` 的 launch 是"一键起整栈"用的，参数默认值面向真机；
本包的 launch 面向**单包联调**：只起感知节点、只暴露与感知有关的参数，
出问题时改动面最小。

launch 文件本身仍是 Python（ROS 2 的 launch 必须是 Python/XML/YAML），
但被启动的是编译出来的 C++ 可执行文件 —— 与 Python 版节点的 `ros2 run` 用法完全一致。

用法::

    ros2 launch nvwa_br_detector detector.launch.py team:=red
    ros2 launch nvwa_br_detector detector.launch.py team:=red debug_gui:=true   # 同时开调试窗口
    ros2 launch nvwa_br_detector detector.launch.py use_depth_image:=false   # 退回点云
    ros2 launch nvwa_br_detector detector.launch.py publish_json:=true       # 额外发 JSON 旁路

调试窗口（debug_gui）
--------------------
窗口是**独立进程**（meic_vision_debug），不是节点里的一段代码：
- 关掉窗口 / 窗口崩溃，感知节点继续跑；
- 没有图形环境时不会去开窗，只打一行可操作的警告；
- 默认关闭：生产启动不应该因为少一个 DISPLAY 就多一个报错。

它只订阅、只渲染，不发布任何东西、不写世界状态表，所以"开着窗口"和"关着窗口"
跑出来的事实必须完全一致 —— 这也是它敢默认关、且敢随便开的原因。
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

#: 被视为"真"的取值（launch 参数是字符串）。
_TRUTHY = {"1", "true", "yes", "on"}

#: 话题留空时 GUI 用的默认值。必须与感知节点的部署默认**完全一致**：
#: 两边指向不同话题时，窗口会显示"没有数据"而节点其实在正常工作，
#: 这种"看起来没图像"的假象比真没图像更难查。
_HEAD_DEFAULTS = ("/nuwa/camera_head/rgb", "/nuwa/camera_head/depth",
                  "/nuwa/camera_head/camera_info")
_WRIST_DEFAULTS = ("/nuwa/camera_wrist/rgb", "/nuwa/camera_wrist/depth",
                   "/nuwa/camera_wrist/camera_info")


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        # 留空 = 走 resolve_config_path 的级联回退（环境变量 -> ament share -> 源码树）。
        # 写死路径是最常见的"换个工作区就跑不起来"的来源，所以默认不写。
        DeclareLaunchArgument(
            "config_path", default_value="",
            description="vision.yaml 路径；留空则自动查找（推荐留空）",
        ),
        DeclareLaunchArgument("team", default_value="red", description="本队颜色 red|blue"),
        DeclareLaunchArgument(
            "odom_topic", default_value="/nuwa/br/odometry",
            description="里程计：视觉据此**自己**判定已静止多久（I1），不接受上层自报",
        ),
        # 默认走深度图：比 PointCloud2 快约两个数量级，且与彩色图天然同帧、同内参、同光学系。
        DeclareLaunchArgument(
            "use_depth_image", default_value="true",
            description="true=深度图反投影（推荐）；false=PointCloud2 回退",
        ),
        # 相机话题留空 = 走 vision.yaml（cameras.head/wrist.* 单一来源）；
        # 非空 = 显式覆盖（实机话题名与部署默认不同时）。
        DeclareLaunchArgument("head_rgb_topic", default_value=""),
        DeclareLaunchArgument("head_depth_topic", default_value=""),
        DeclareLaunchArgument("head_info_topic", default_value=""),
        DeclareLaunchArgument("wrist_rgb_topic", default_value=""),
        DeclareLaunchArgument("wrist_depth_topic", default_value=""),
        DeclareLaunchArgument("wrist_info_topic", default_value=""),
        DeclareLaunchArgument(
            "publish_json", default_value="false",
            description="是否额外发 /nuwa/vision/*_json 调试旁路（契约走自定义消息）",
        ),
        DeclareLaunchArgument("scan_idle_hz", default_value="5.0", description="空闲扫描频率"),
        DeclareLaunchArgument("scan_boost_hz", default_value="20.0", description="被请求时的扫描频率"),
        DeclareLaunchArgument(
            "log_period_s", default_value="5.0",
            description="快照日志的最小间隔（世界状态变化时另有一次）",
        ),
        # ---- 调试窗口（可选）----
        DeclareLaunchArgument(
            "debug_gui", default_value="false",
            description="true=同时启动四联调试窗口（独立进程，关掉不影响感知）",
        ),
        DeclareLaunchArgument(
            "debug_rate", default_value="5.0",
            description="调试窗口刷新率 Hz（只影响画面；与相机/识别频率无关）",
        ),
        DeclareLaunchArgument(
            "debug_camera", default_value="head",
            description="窗口看哪路相机 head|wrist|both",
        ),
        DeclareLaunchArgument(
            "debug_overlay", default_value="overview",
            description="叠加模式 overview|geometry|color|logo",
        ),
        Node(
            package="nvwa_br_detector",
            executable="meic_vision_node",
            name="meic_vision_node",
            output="screen",
            parameters=[{
                "config_path": LaunchConfiguration("config_path"),
                "team": LaunchConfiguration("team"),
                "odom_topic": LaunchConfiguration("odom_topic"),
                "use_depth_image": ParameterValue(LaunchConfiguration("use_depth_image"), value_type=bool),
                "head_rgb_topic": LaunchConfiguration("head_rgb_topic"),
                "head_depth_topic": LaunchConfiguration("head_depth_topic"),
                "head_info_topic": LaunchConfiguration("head_info_topic"),
                "wrist_rgb_topic": LaunchConfiguration("wrist_rgb_topic"),
                "wrist_depth_topic": LaunchConfiguration("wrist_depth_topic"),
                "wrist_info_topic": LaunchConfiguration("wrist_info_topic"),
                "publish_json": ParameterValue(LaunchConfiguration("publish_json"), value_type=bool),
                "scan_idle_hz": LaunchConfiguration("scan_idle_hz"),
                "scan_boost_hz": LaunchConfiguration("scan_boost_hz"),
                "log_period_s": LaunchConfiguration("log_period_s"),
            }],
        ),
        OpaqueFunction(function=_debug_gui_actions),
    ])


def _truthy(value: str) -> bool:
    return value.strip().lower() in _TRUTHY


def _debug_gui_actions(context, *args, **kwargs):
    """按需启动调试窗口，并打印一份"这次到底起了什么"的摘要。

    为什么用 OpaqueFunction 而不是 IfCondition
    ----------------------------------------
    这里要在**启动期**读环境变量做决定（有没有图形界面），IfCondition 只能判断
    launch 参数，读不到 DISPLAY。没有显示环境却硬起窗口，结果是满屏 GTK 报错，
    看起来像"视觉栈崩了"——最误导人的一种失败方式。

    摘要行不是装饰：`debug_gui` 到底起没起、话题指向哪里、刷新率多少，
    现场排障第一眼看的就是这几个数。
    """
    want_gui = _truthy(LaunchConfiguration("debug_gui").perform(context))
    rate = LaunchConfiguration("debug_rate").perform(context)
    camera = LaunchConfiguration("debug_camera").perform(context).strip() or "head"
    overlay = LaunchConfiguration("debug_overlay").perform(context).strip() or "overview"
    team = LaunchConfiguration("team").perform(context)

    head_rgb = LaunchConfiguration("head_rgb_topic").perform(context).strip()
    head_depth = LaunchConfiguration("head_depth_topic").perform(context).strip()
    head_info = LaunchConfiguration("head_info_topic").perform(context).strip()
    wrist_rgb = LaunchConfiguration("wrist_rgb_topic").perform(context).strip()
    wrist_depth = LaunchConfiguration("wrist_depth_topic").perform(context).strip()
    wrist_info = LaunchConfiguration("wrist_info_topic").perform(context).strip()

    display = (os.environ.get("DISPLAY", "").strip() or
               os.environ.get("WAYLAND_DISPLAY", "").strip())

    actions = []

    # 摘要：一眼看清"这次起了什么"。留空的话题表示走 vision.yaml，这里如实写"配置默认"。
    actions.append(LogInfo(msg=(
        "[启动摘要] 感知节点=meic_vision_node（本 launch 进程内，PID 见上方）"
        f" | 调试窗口={'开' if want_gui else '关'}"
        f" | 图形环境={'有(' + display + ')' if display else '无'}"
        f" | GUI 刷新={rate} Hz（与相机/识别频率无关）"
        f" | 头部话题 rgb={head_rgb or '配置默认'} depth={head_depth or '配置默认'}"
        f" info={head_info or '配置默认'}"
        f" | 腕部话题 rgb={wrist_rgb or '配置默认'} · 相机驱动不由本 launch 启动"
    )))

    if not want_gui:
        return actions

    if not display:
        # 关键决策：不硬起窗口。窗口起不来不该拖累感知节点，也不该刷一屏 GTK 报错。
        actions.append(LogInfo(msg=(
            "[WARN] 没有图形环境（DISPLAY / WAYLAND_DISPLAY 均未设置）：不启动调试窗口，"
            "感知节点继续正常运行。"
            "需要出图时用离屏方式：ros2 run nvwa_br_detector meic_vision_debug "
            "--synthetic --save /tmp/view.png"
        )))
        return actions

    # 话题留空时**必须补齐**再传：调试窗口不接受空话题名（会直接报
    # "Invalid topic name: topic name must not be empty string" 并退出）。
    # 又因为"留空"在感知节点那边的含义是"走 vision.yaml"，这里补齐成同一套默认值，
    # 保证窗口看的就是节点在用的那几路。
    arguments = [
        "--mode", camera,
        "--overlay", overlay,
        "--rate", rate,
        "--team", team,
        "--head-rgb", head_rgb or _HEAD_DEFAULTS[0],
        "--head-depth", head_depth or _HEAD_DEFAULTS[1],
        "--head-info", head_info or _HEAD_DEFAULTS[2],
        "--wrist-rgb", wrist_rgb or _WRIST_DEFAULTS[0],
        "--wrist-depth", wrist_depth or _WRIST_DEFAULTS[1],
        "--wrist-info", wrist_info or _WRIST_DEFAULTS[2],
    ]

    actions.append(Node(
        package="nvwa_br_detector",
        executable="meic_vision_debug",
        name="meic_vision_debug",
        output="screen",
        arguments=arguments,
    ))
    return actions
