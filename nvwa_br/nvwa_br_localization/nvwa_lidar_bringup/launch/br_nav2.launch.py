"""BR 导航栈启动层（Nav2 四舵轮全向）。

这是一个**薄包装**：自己不建节点、不复制参数，只是把上游
`pb2025_nav_bringup/bringup_launch.py` 用我们的 `nav2_params_br.yaml` 拉起来。

## 为什么必须经上游 launch，不能直接 ros2 run

`nav2_params_br.yaml` 里观测源写的是：

    topic: <robot_namespace>/terrain_map_ext
    sensor_frame: front_mid360

`<robot_namespace>` 是上游约定的**占位符**，由 `bringup_launch.py` 里的
`ReplaceString` 按 `namespace` 参数替换掉（空命名空间时替换成空串，得到
`/terrain_map_ext`）。

直接 `ros2 run nav2_planner planner_server --params-file nav2_params_br.yaml`
会让占位符原样进到 costmap 里，然后在 configure 阶段炸掉：

    Invalid topic name: topic name must not contain characters other than
    alphanumerics, '_', '~', '{', or '}': '<robot_namespace>/terrain_map_ext'

而 RFC 允许 `~` `{}`、不允许 `<` `>`——所以这不是"看着别扭"，是硬错误。
我们不改上游 launch，也不把手写死成绝对路径，而是复用它的替换逻辑。

## 帧链

    map ──(small_gicp_relocalization)──> odom ──(sensor_scan_generation)──> base_footprint
                                              └──(fake_vel_transform)──> base_footprint_fake

`base_footprint_fake` 是上游为规避自变换加的：`fake_vel_transform` 无条件启动，
若把它的子帧也叫 `base_footprint`，就会发出 `base_footprint->base_footprint`
的自变换，planner 的 TF 缓冲会持续报错、规划直接失败。我们的 config 里
`robot_base_frame` 一律用它。

## 用法

    # 开箱即用：地图用上游包自带 full_map；先验点云留空（上游不安装 PCD），
    # 没有先验点云时 small_gicp 只发布 init_pose 的 map->odom，导航仍可规划。
    ros2 launch nvwa_lidar_bringup br_nav2.launch.py

    # 赛场专用图（推荐：上游那份是实验室楼，不是赛场）
    ros2 launch nvwa_lidar_bringup br_nav2.launch.py \\
        map:=/abs/field_map.yaml prior_pcd_file:=/abs/field_map.pcd

    # 组合式容器跑不动时
    ros2 launch nvwa_lidar_bringup br_nav2.launch.py use_composition:=False
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_dir = get_package_share_directory("nvwa_lidar_bringup")
    pb_bringup_dir = get_package_share_directory("pb2025_nav_bringup")

    default_params = os.path.join(bringup_dir, "config", "nav2_params_br.yaml")
    # 地图默认用上游包自带的那份（map/reality/full_map.* 确实会被安装）。
    # 不要用 install 前缀往上爬去猜仓库里的 data/——install 前缀是可配置的
    # （我们自己的 CI 就装在 /tmp/im），爬出来的路径根本不存在。
    default_map = os.path.join(pb_bringup_dir, "map", "reality", "full_map.yaml")
    # 先验点云不能指向上游 share：上游**只把 PCD 留在源码树里，没有安装**
    # （233 MB 样例数据），installed share 下 pcd/reality/ 是空目录，
    # 指过去必然报 "Couldn't read PCD file"。
    # 有 NVWA_ROOT 时用本仓库的 data/prior_maps，否则留空由使用方显式指定。
    _nvwa_root = os.environ.get("NVWA_ROOT", "")
    default_pcd = (
        os.path.join(_nvwa_root, "data", "prior_maps", "pcd", "reality", "full_map.pcd")
        if _nvwa_root else ""
    )

    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    map_yaml = LaunchConfiguration("map")
    prior_pcd = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pb_bringup_dir, "launch", "bringup_launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml,
            "prior_pcd_file": prior_pcd,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
            "log_level": log_level,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="", description="顶层命名空间"),
        DeclareLaunchArgument("slam", default_value="False",
                              description="True 走 slam_toolbox，False 走先验点云重定位"),
        DeclareLaunchArgument("map", default_value=default_map,
                              description="静态地图 yaml（costmap static_layer 用）"),
        DeclareLaunchArgument("prior_pcd_file", default_value=default_pcd,
                              description="先验点云 PCD（small_gicp 重定位用）"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("params_file", default_value=default_params,
                              description="NVWA 的 Nav2 参数（四舵轮全向 + 假基座帧）"),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument("use_composition", default_value="True",
                              description="上游默认组合式；容器里跑不动时改 False"),
        DeclareLaunchArgument("use_respawn", default_value="False"),
        DeclareLaunchArgument("log_level", default_value="info"),
        nav2_bringup,
    ])
