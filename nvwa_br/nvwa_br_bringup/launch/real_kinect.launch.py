"""真机一键启动：Azure Kinect 驱动 + 感知节点 + 调试窗口（可选）。

解决什么问题
------------
`azure_kinect_ros_driver` 发的是 `/rgb/image_raw`、`/depth_to_rgb/image_raw`、
`/rgb/camera_info`，而感知节点和调试窗口等的是 `/nuwa/camera_head/*`。
名字对不上，症状就是感知节点日志里那一行：

    深度/彩色输入 ............ 等待话题
    内参 camera_info .......... 等待话题

"等待话题"看着像"相机还没起来"，实际是**话题名不匹配**——这是最容易查错方向的一类问题。

这里不要求你改代码或改配置：启动本文件时给驱动加上重映射，让全仓库所有工具
（感知节点、调试窗口、diagnose_input_chain、measure_fact_availability）都不必再改。

用法
----
    # 驱动已在别处运行？只起感知节点 + 调试窗口，并给节点指对话题：
    ros2 launch nvwa_br_bringup real_kinect.launch.py start_driver:=false \
        head_frame:=rgb_camera_link

    # 全部由本文件代起（推荐）：
    ros2 launch nvwa_br_bringup real_kinect.launch.py

    # 只看调试窗口、不要感知节点：
    ros2 launch nvwa_br_bringup real_kinect.launch.py start_driver:=false vision:=false

关键参数
--------
color_resolution  默认 720P。1536P 是 2048x1536（每帧约 3 MB），单帧传输就可能把
                  链路和 CPU 拖垮，帧龄超过 pose_max_age_s(0.10 s) 后事实会整片过期
                  —— 表现为"有画面但永远不可抓"。先在 720P 下把链路跑通，再谈分辨率。
head_frame        彩色/深度共用的坐标系。**必须与驱动实际发布的 frame_id 一致**：
                  RGB 对齐深度（/depth_to_rgb/*）是 rgb_camera_link；
                  若改用非对齐深度（/depth/image_raw）则为 depth_camera_link，
                  但那样两路 frame 不同，本节点会拒帧，所以默认走对齐深度。

证据等级：本文件在真机上的运行结果为 NOT_RUN（编写环境无 Kinect）。
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, LogInfo,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# 驱动侧话题 -> 本仓库统一话题。改这里就能适配别的相机。
# 已知不兼容组合（本仓库真实踩过，且都是"进程活着但相机不出图"的形态）：
#   * WFOV_UNBINNED 深度模式只支持 5/15/30 里的部分帧率，写 30 会
#     `failed to set camera_fps` 然后 **不启动相机**；
#   * `point_cloud:=false` 必须同时 `rgb_point_cloud:=false`，否则驱动报
#     `Incompatible options: cannot generate RGB point cloud if point_cloud is not enabled.`
#     并**静默不启动相机**。这两条曾让现场误判为 USB/硬件故障。
UNBINNED_FPS = ("5", "15")
DEPTH_MODES = ("NFOV_UNBINNED", "NFOV_2X2BINNED", "WFOV_UNBINNED", "WFOV_2X2BINNED", "PASSIVE_IR")


def _validated_driver_args(context):
    """参数自检：不兼容组合直接**启动失败**，而不是让相机静默不工作。

    静默失败是这套硬件最贵的坑：驱动进程在、日志里只有一行 error、
    感知节点只会显示"等待话题"，看起来像硬件坏了。
    """
    # 驱动在**另一个工作空间**（/data/RGBD/azure_kinect_ws 之类）。没 source 时
    # launch 只会抛一句 "package 'azure_kinect_ros_driver' not found, searching: [...]"，
    # 看不出该干什么。这里提前查一次，直接把该敲的命令打出来。
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory("azure_kinect_ros_driver")
    except Exception as exc:
        raise RuntimeError(
            "找不到 azure_kinect_ros_driver —— 相机驱动装在**另一个工作空间**，"
            "需要先 source 它再 launch：\n"
            "    source /data/RGBD/azure_kinect_ws/install/setup.bash\n"
            "    source /data/workspace/nvwa_vision/install/setup.bash\n"
            "    ros2 launch nvwa_br_bringup real_kinect.launch.py\n"
            "（或者干脆用 ./start.sh，它会自己找驱动工作空间。）"
            f"原始错误：{exc}")

    fps = str(LaunchConfiguration("fps").perform(context)).strip()
    depth_mode = str(LaunchConfiguration("depth_mode").perform(context)).strip()
    if depth_mode not in DEPTH_MODES:
        raise RuntimeError(
            f"depth_mode={depth_mode} 不支持，可选：{', '.join(DEPTH_MODES)}")
    if depth_mode == "WFOV_UNBINNED" and fps not in UNBINNED_FPS:
        raise RuntimeError(
            f"WFOV_UNBINNED 不支持 fps={fps}（只支持 {'/'.join(UNBINNED_FPS)}）。"
            "写 30 会让驱动 failed to set camera_fps 并**不启动相机**；"
            "要 30 FPS 请用 depth_mode:=NFOV_UNBINNED。")
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("azure_kinect_ros_driver"), "launch", "driver.launch.py"])),
        launch_arguments={
            "color_resolution": LaunchConfiguration("color_resolution"),
            "fps": LaunchConfiguration("fps"),
            "depth_mode": LaunchConfiguration("depth_mode"),
            # 两条必须**同时** false：只关 point_cloud 会被驱动判为不兼容组合。
            "point_cloud": "false",
            "rgb_point_cloud": "false",
        }.items(),
    )
    remap = str(LaunchConfiguration("remap_driver").perform(context)).strip().lower()
    if remap not in ("true", "1", "yes"):
        return [driver]
    # 需要统一成 /nuwa/camera_head/* 时才包重映射——注意它只影响精确匹配的
    # 发布者（*.compressed 之类仍留原名），所以默认不开。
    return [GroupAction(actions=[SetRemap(src=src, dst=dst) for src, dst in REMAPS] + [driver])]


REMAPS = [
    ("/rgb/image_raw", "/nuwa/camera_head/rgb"),
    ("/rgb/camera_info", "/nuwa/camera_head/camera_info"),
    # RGB 对齐深度：与彩色同坐标系、同内参，是做 2D->3D 的前提。
    ("/depth_to_rgb/image_raw", "/nuwa/camera_head/depth"),
    ("/depth_to_rgb/camera_info", "/nuwa/camera_head/depth_camera_info"),
]


def generate_launch_description() -> LaunchDescription:
    namespace = "kinect"
    return LaunchDescription([
        DeclareLaunchArgument(
            "dds_shm", default_value="true",
            description="启用 Fast DDS 大消息共享内存配置（512 MB 段）。"
                        "关闭后 3.69 MB 的图像帧送不动，实测订阅端 12 秒收到 0 帧"),
        # 必须在任何 Node 之前：决定子进程的 DDS 传输配置。
        SetEnvironmentVariable(
            "FASTRTPS_DEFAULT_PROFILES_FILE",
            PathJoinSubstitution([FindPackageShare("nvwa_br_bringup"), "config",
                                  "fastdds_shm.xml"]),
            condition=IfCondition(LaunchConfiguration("dds_shm")),
        ),
        DeclareLaunchArgument("team", default_value="red", description="本队颜色 red|blue"),
        DeclareLaunchArgument("start_driver", default_value="true",
                              description="是否由本文件启动 Azure Kinect 驱动"),
        DeclareLaunchArgument(
            "base_frame", default_value="",
            description="事实所在的基准坐标系。留空=用 vision.yaml 配置（上机器人时必须留空，"
                        "用 base_link）。手持无底盘时传 base_frame:=rgb_camera_link，"
                        "此时 TF 查询退化为单位变换，事实写在相机系里"),
        DeclareLaunchArgument("vision", default_value="true", description="是否启动感知节点"),
        DeclareLaunchArgument(
            "camera_only_preview", default_value="false",
            description="仅手持台架：必须同时传 base_frame:=rgb_camera_link；"
                        "只发布相机系几何诊断，不产生正式可抓取事实"),
        DeclareLaunchArgument("debug", default_value="true",
                              description="是否启动调试窗口（独立观察者，关掉不影响感知）"),
        DeclareLaunchArgument("color_resolution", default_value="720P",
                              description="720P/1080P/1440P/1536P/2160P；越高越吃带宽"),
        DeclareLaunchArgument(
            "fps", default_value="15",
            description="驱动帧率 5/15/30；WFOV_UNBINNED 只支持 5/15（默认 15 = 实测稳定 9~13 Hz）"),
        DeclareLaunchArgument(
            "depth_mode", default_value="WFOV_UNBINNED",
            description="深度模式；WFOV_UNBINNED 视野最宽，但 fps 只能 5/15"),
        DeclareLaunchArgument("head_frame", default_value="rgb_camera_link",
                              description="彩色/深度共用坐标系，必须与驱动 frame_id 一致"),
        # 以下四个默认值 = Azure Kinect 驱动的**原始**话题名（与 ./start.sh 一致）。
        # 换相机只改这里，不要靠 remap 去凑名字。
        DeclareLaunchArgument("rgb_topic", default_value="/rgb/image_raw",
                              description="彩色话题（驱动原始名）"),
        DeclareLaunchArgument("depth_topic", default_value="/depth_to_rgb/image_raw",
                              description="与彩色对齐的深度话题（驱动原始名）"),
        DeclareLaunchArgument("info_topic", default_value="/rgb/camera_info",
                              description="彩色内参话题（驱动原始名）"),
        DeclareLaunchArgument("remap_driver", default_value="false",
                              description="是否把驱动输出重映射到 /nuwa/camera_head/*（默认关；"
                                          "实测只对部分发布者生效，会造成半改不改的话题名）"),
        DeclareLaunchArgument("debug_rate", default_value="5",
                              description="调试窗口刷新率 Hz"),

        LogInfo(condition=IfCondition(LaunchConfiguration("start_driver")),
                msg="启动 Azure Kinect 驱动，并把 /rgb 与 /depth_to_rgb 重映射到 /nuwa/camera_head/*"),

        DeclareLaunchArgument("stone", default_value="false"),
        # Separate inference process from whether production consumes its detections.
        # Required because CAMERA_ONLY keeps formal stone facts disabled.
        DeclareLaunchArgument("stone_input_enabled", default_value=LaunchConfiguration("stone")),
        DeclareLaunchArgument("stone_model", default_value=""),
        DeclareLaunchArgument("stone_sha256", default_value="19c554956bdfaad1fca6989d13962e8153b8b2b5a0fd2c9c5feaf49d3c560179"),
        DeclareLaunchArgument("stone_calibrated", default_value="false"),
        DeclareLaunchArgument("stone_domain_validated", default_value="false"),
        DeclareLaunchArgument("stone_backend", default_value="cpu"),
        Node(condition=IfCondition(LaunchConfiguration("stone")),
             package="nvwa_tr_stone", executable="stone_node", output="screen",
             parameters=[{"model_path": LaunchConfiguration("stone_model"),
                          "model_sha256": LaunchConfiguration("stone_sha256"),
                          "backend": LaunchConfiguration("stone_backend")}]),

        # 驱动：**默认不加任何重映射**，驱动发什么话题名就是什么。
        #
        # 为什么改：原来整组加重映射，实测只对一部分发布者生效——
        # `/depth_to_rgb/image_raw` 被改走了，而 `/depth_to_rgb/image_raw/compressed`、
        # `/depth/image_raw` 仍留原名，`/rgb/image_raw` 直接消失。于是同一套启动里
        # 出现"半改不改"的话题名，节点/窗口很容易订到空话题，症状正是
        # "launch 打开相机不出画面，但 ./start.sh 一切正常"。
        # 现在与 start.sh 完全一致：驱动原样发，消费者显式指名原始话题。
        # 需要另一套名字时用 remap_driver:=true（给非 Kinect 相机适配用）。
        GroupAction(
            condition=IfCondition(LaunchConfiguration("start_driver")),
            actions=[OpaqueFunction(function=_validated_driver_args)],
        ),

        # 感知节点：只发事实，不驱动动作。
        Node(
            condition=IfCondition(LaunchConfiguration("vision")),
            package="nvwa_br_detector",
            executable="meic_vision_node",
            name="meic_vision_node",
            output="screen",
            parameters=[{
                "stone_enabled": ParameterValue(LaunchConfiguration("stone_input_enabled"), value_type=bool),
                "stone_calibrated": ParameterValue(LaunchConfiguration("stone_calibrated"), value_type=bool),
                "stone_domain_validated": ParameterValue(LaunchConfiguration("stone_domain_validated"), value_type=bool),
                "stone_sha256": LaunchConfiguration("stone_sha256"),
                "team": LaunchConfiguration("team"),
                "use_depth_image": True,
                "camera_only_preview": ParameterValue(
                    LaunchConfiguration("camera_only_preview"), value_type=bool),
                # 与 ./start.sh 完全同源：直接订阅驱动的原始话题名，不做重映射。
                "head_rgb_topic": LaunchConfiguration("rgb_topic"),
                "head_depth_topic": LaunchConfiguration("depth_topic"),
                "head_info_topic": LaunchConfiguration("info_topic"),
                "head_frame": LaunchConfiguration("head_frame"),
                "base_frame": LaunchConfiguration("base_frame"),
            }],
        ),

        # 调试窗口：独立观察者节点，只订阅/渲染，不写世界状态、不参与控制。
        # 调试窗口：**必须显式传话题**。
        # 它自己有默认值 /nuwa/camera_head/*，而驱动发的是 /rgb/image_raw ——
        # 不传参数就订阅到不存在的空话题，窗口一片黑，看着像"相机没出图"。
        Node(
            condition=IfCondition(LaunchConfiguration("debug")),
            package="nvwa_br_detector",
            executable="meic_vision_debug",
            name="meic_vision_debug",
            output="screen",
            arguments=[
                "--rate", LaunchConfiguration("debug_rate"),
                "--team", LaunchConfiguration("team"),
                "--head-rgb", LaunchConfiguration("rgb_topic"),
                "--head-depth", LaunchConfiguration("depth_topic"),
                "--head-info", LaunchConfiguration("info_topic"),
            ],
        ),
    ])
