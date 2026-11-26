"""按 profile 启动 Livox 驱动，一套参数切两组雷达。

    # 用默认 profile（config/lidar_profiles.yaml 的 default_profile）
    ros2 launch nvwa_lidar_bringup lidar_driver.launch.py

    # 换成第二台
    ros2 launch nvwa_lidar_bringup lidar_driver.launch.py profile:=mid360_b

    # 只看解析结果、不启动（切换前先确认没指错配置）
    ros2 launch nvwa_lidar_bringup lidar_driver.launch.py profile:=hap dry_run:=true

    # 跳过网络自检
    ros2 launch nvwa_lidar_bringup lidar_driver.launch.py preflight:=false

为什么要这层封装（而不是直接跑 livox_ros_driver2 自带的 launch）
----------------------------------------------------------------
上游 `msg_MID360_launch.py` 把 `frame_id` 硬编码成 `livox_frame`，
而本仓库 URDF 里雷达 link 是 `${prefix}mid360`（front_mid360）。直接跑上游
launch，点云的 frame_id 与 TF 对不上；换雷达时还得手改 JSON 里的 IP。
这两件事都表现为"起来了但没数据/看不见"，很难查。

本文件**不修改 vendored 驱动**，只是用它自己的参数接口重新组织启动方式。
改动留痕见 docs/lidar/LIDAR_SWITCHING.md。
"""

import os
import sys

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lidar_profile  # noqa: E402  （随本包安装到 share/launch）

PREFLIGHT_TIMEOUT_S = 8


def _build(context):
    name = LaunchConfiguration("profile").perform(context).strip()
    dry_run = LaunchConfiguration("dry_run").perform(context).lower() in (
        "true", "1", "yes")
    preflight = LaunchConfiguration("preflight").perform(context).lower() in (
        "true", "1", "yes")

    try:
        profile = lidar_profile.resolve_profile(name or None)
    except (FileNotFoundError, KeyError, ValueError) as error:
        # 这里是**硬失败**：配置指错的时候绝不能"启动一个没数据的驱动"，
        # 那种情况排查成本远高于直接报错。
        raise RuntimeError(f"雷达 profile 解析失败: {error}") from error

    actions = [
        LogInfo(msg=(
            f"[NVWA] 雷达 profile = {profile['name']} "
            f"({profile.get('description', '')})")),
        LogInfo(msg=(
            f"[NVWA] frame_id = {profile['frame_id']}   "
            f"config = {profile['user_config_path']}")),
        LogInfo(msg=(
            f"[NVWA] 本机 {profile.get('host_ip')} → 雷达 "
            f"{profile.get('lidar_ip')}；话题 "
            f"{profile['lid_topic']} / {profile['imu_topic']}")),
    ]

    if dry_run:
        actions.append(LogInfo(msg="[NVWA] dry_run=true：只做解析，不启动驱动"))
        return actions

    # Livox SDK2 的 .so 由本包装到 <prefix>/lib（见 CMakeLists.txt 的说明）。
    # 驱动节点是 class_loader 组件，运行时才 dlopen 这个库；干净机器上
    # LD_LIBRARY_PATH 里没有它就会：
    #   Could not load library dlopen error: liblivox_lidar_sdk_shared.so
    # 这里显式前置，不依赖 ament 生成的环境钩子，装到哪都能找到。
    prefix = get_package_prefix("nvwa_lidar_bringup")
    sdk_lib_dir = os.path.join(prefix, "lib")
    inherited = os.environ.get("LD_LIBRARY_PATH", "")
    actions.append(SetEnvironmentVariable(
        "LD_LIBRARY_PATH",
        sdk_lib_dir + (":" + inherited if inherited else "")))
    actions.append(LogInfo(msg=f"[NVWA] LD_LIBRARY_PATH 前置 {sdk_lib_dir}"))

    if preflight:
        # 可执行装在 install 前缀的 lib/<包名>/ 下，不是 share 下
        script = os.path.join(
            get_package_prefix("nvwa_lidar_bringup"),
            "lib", "nvwa_lidar_bringup", "lidar_netcheck.py")
        # 安装目录里可能没有可执行位，直接交给 python3 跑更稳
        actions.append(ExecuteProcess(
            cmd=[sys.executable, script, "--profile", profile["name"]],
            output="screen",
            # 网络不通不该拦住启动：有些人是用录好的 bag 或仿真，
            # 自检结论已打印出来，由人决定要不要继续。
            on_exit=lambda event, _ctx: None,
            respawn=False,
        ))

    actions.append(Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_lidar_publisher",
        output="screen",
        parameters=lidar_profile.driver_parameters(profile),
    ))

    actions.append(LogInfo(msg=(
        f"[NVWA] 驱动已启动。确认数据：ros2 topic hz {profile['lid_topic']}；"
        f"若没有输出，先看上面的网络自检结论。")))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "profile", default_value="",
            description="雷达 profile 名；留空用 lidar_profiles.yaml 的 default_profile"),
        DeclareLaunchArgument(
            "dry_run", default_value="false",
            description="true = 只打印解析结果，不启动驱动"),
        DeclareLaunchArgument(
            "preflight", default_value="true",
            description="true = 启动前跑一遍网络自检"),
        OpaqueFunction(function=_build),
    ])
