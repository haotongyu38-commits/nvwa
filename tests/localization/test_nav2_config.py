"""Nav2 四舵轮全向配置的回归测试（A09）。

这些用例守的是**踩过的坑**，不是"文件存在"这种废话：

1. `robot_base_frame` 一律必须是 `base_footprint_fake`。上游 `fake_vel_transform`
   无条件启动，若子帧也叫 `base_footprint`，就会发出 `base_footprint->base_footprint`
   的自变换，planner 的 TF 缓冲持续报错、规划直接失败。
2. 控制器必须是全向的那个插件。换回差速控制器不会报错，只会**悄悄失去横移能力**
   ——车看着在走，实际上再也过不了窄道。
3. 局部代价地图的 global_frame 必须是 `odom`（跟随里程计），全局必须是 `map`。
   写反了不会崩，只会让代价地图在错误坐标系里累积。
4. YAML 里的 `<robot_namespace>` 占位符必须由 launch 替换。直接 `ros2 run --params-file`
   会把它原样带进 costmap，configure 阶段硬报 `Invalid topic name`。
"""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
BRINGUP = REPO / "nvwa_br" / "nvwa_br_localization" / "nvwa_lidar_bringup"
PARAMS = BRINGUP / "config" / "nav2_params_br.yaml"
LAUNCH = BRINGUP / "launch" / "br_nav2.launch.py"


@pytest.fixture(scope="module")
def params() -> dict:
    assert PARAMS.is_file(), f"缺少 Nav2 参数文件：{PARAMS}"
    return yaml.safe_load(PARAMS.read_text(encoding="utf-8"))


def _costmaps(params: dict) -> list[tuple[str, dict]]:
    """取出 local_costmap / global_costmap 的 ros__parameters 子树。"""
    out = []
    for name in ("local_costmap", "global_costmap"):
        assert name in params, f"缺少 {name} 配置"
        out.append((name, params[name][name]["ros__parameters"]))
    return out


def test_robot_base_frame_avoids_self_transform(params: dict) -> None:
    """所有节点都不能把 robot_base_frame 设成 base_footprint。"""
    bad = []
    for name, sub in _costmaps(params):
        if sub.get("robot_base_frame") != "base_footprint_fake":
            bad.append(f"{name}.robot_base_frame = {sub.get('robot_base_frame')!r}")
    # bt_navigator 的 robot_base_frame 必须与代价地图一致，否则取不到位姿。
    # 注意 fake_vel_transform 自己的 robot_base_frame 就是 base_footprint（正确）——
    # 它的子帧才是 base_footprint_fake，所以这个节点不参与本项检查。
    bt = params.get("bt_navigator", {}).get("ros__parameters", {})
    if bt.get("robot_base_frame") not in (None, "base_footprint_fake"):
        bad.append(f"bt_navigator.robot_base_frame = {bt['robot_base_frame']!r}")
    assert not bad, (
        "robot_base_frame 必须是 base_footprint_fake，否则 fake_vel_transform "
        f"会发出自变换、规划失败：{bad}"
    )


def test_controller_is_omnidirectional(params: dict) -> None:
    """控制器必须是全向 PID 追踪，不能退回差速控制器。"""
    sub = params["controller_server"]["ros__parameters"]
    plugin = sub["FollowPath"]["plugin"]
    assert plugin == "pb_omni_pid_pursuit_controller::OmniPidPursuitController", (
        f"控制器插件是 {plugin}，不是全向的那个；换回差速会悄悄失去横移能力"
    )
    # 全向底盘必须有横向速度范围，且上下限对称（实车左右横移能力一致）
    vmin, vmax = sub["FollowPath"]["v_linear_min"], sub["FollowPath"]["v_linear_max"]
    assert vmin < 0 < vmax, f"v_linear 范围 {vmin}..{vmax} 不合理"
    assert abs(vmin + vmax) < 1e-9, f"v_linear 上下限不对称：{vmin} / {vmax}"


def test_costmap_frames_distinguish_local_and_global(params: dict) -> None:
    """局部走 odom、全局走 map；写反不会崩但会算错。"""
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    glob = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert local["global_frame"] == "odom", f"局部代价地图 global_frame={local['global_frame']!r}"
    assert glob["global_frame"] == "map", f"全局代价地图 global_frame={glob['global_frame']!r}"
    assert local["rolling_window"] is True, "局部代价地图必须是滚动窗口"


def test_namespace_placeholder_requires_launch(params: dict) -> None:
    """占位符一旦出现，就必须走 launch 替换；直接 --params-file 会硬报错。"""
    text = PARAMS.read_text(encoding="utf-8")
    if "<robot_namespace>" not in text:
        pytest.skip("当前参数文件不含占位符")
    # 只看注释之外的部分：注释里提到占位符是正常的文档说明
    for line in text.splitlines():
        code = line.split("#", 1)[0]
        if "<robot_namespace>" not in code:
            continue
        assert code.strip().startswith("topic:"), (
            f"占位符出现在非 topic 行：{code.strip()!r}"
        )
        assert "<robot_namespace>/" in code, (
            f"占位符后面必须紧跟 '/'，否则替换后不是合法话题名：{code.strip()!r}"
        )


def test_launch_wraps_upstream_bringup() -> None:
    """我们的启动层必须复用上游 bringup（占位符替换在那儿实现）。"""
    assert LAUNCH.is_file(), f"缺少启动层：{LAUNCH}"
    text = LAUNCH.read_text(encoding="utf-8")
    assert "pb2025_nav_bringup" in text, "启动层没有复用上游 bringup_launch.py"
    assert "bringup_launch.py" in text, "启动层没有包含上游 bringup_launch.py"
    assert "nav2_params_br.yaml" in text, "启动层没有默认指向我们的参数文件"


def test_launch_declares_arguments() -> None:
    """启动层必须真的能被解析，且参数齐全。

    安装前缀沿用仓库约定：`NVWA_INSTALL_PREFIX`，默认 `/tmp/im`。
    （原来硬编码 `/tmp/im`，换成别的 build/install base 跑就会假失败。）
    """
    # br_nav2.launch.py 需要这两个包同时在场才解析得动
    required = ("nvwa_lidar_bringup", "pb2025_nav_bringup")
    prefix = os.environ.get("NVWA_INSTALL_PREFIX", "/tmp/im")

    proc = subprocess.run(
        ["bash", "-lc",
         "source /opt/ros/humble/setup.sh && "
         f"source {prefix}/setup.bash 2>/dev/null; "
         f"ros2 launch nvwa_lidar_bringup {LAUNCH.name} --show-args"],
        capture_output=True, text=True, timeout=120,
    )
    output = proc.stderr + proc.stdout
    missing = [name for name in required if f"package '{name}' not found" in output]
    if missing:
        pytest.skip(f"工作区未完整构建（缺 {missing}），跳过参数解析检查")
    assert proc.returncode == 0, f"launch 解析失败：{proc.stderr[-800:]}"
    for arg in ("map", "prior_pcd_file", "params_file", "use_composition", "slam"):
        assert f"'{arg}'" in proc.stdout, f"启动层缺少参数 {arg}"


def test_fake_vel_transform_spin_speed_is_zero(params: dict) -> None:
    """自转速度必须为 0。

    `fake_vel_transform::transformVelocity()` 把 `spin_speed_` **加到每一条**底盘
    角速度上（`aft_tf_vel.angular.z = twist->angular.z + spin_speed_`）。
    上游 reality 配置写的是 3.14，等于只要导航给速度，底盘就额外自转 180°/s；
    上游自己的 simulation 配置早就改成 0.0 并注明"车原地打转不走"。
    """
    sub = params["fake_vel_transform"]["ros__parameters"]
    assert sub["init_spin_speed"] == 0.0, (
        f"init_spin_speed={sub['init_spin_speed']}，底盘会被额外叠加自转"
    )


def test_fake_vel_transform_uses_real_parameter_names(params: dict) -> None:
    """只允许出现源码里真实 declare 过的参数名。

    写错的参数名不会报错，只会被静默忽略、走默认值——本项目就踩过
    `use_relative_base_footprint`（真名 `use_relative_gimbal_yaw`）被忽略。
    """
    source = (
        REPO / "nvwa_br" / "nvwa_br_localization" / "fake_vel_transform"
        / "src" / "fake_vel_transform.cpp"
    ).read_text(encoding="utf-8")
    declared = set()
    for line in source.splitlines():
        if "declare_parameter" in line:
            start = line.find('"')
            end = line.find('"', start + 1)
            if start >= 0 and end > start:
                declared.add(line[start + 1:end])
    assert declared, "没有从源码里解析出任何 declare_parameter"

    sub = params["fake_vel_transform"]["ros__parameters"]
    unknown = sorted(set(sub) - declared - {"use_sim_time"})
    assert not unknown, f"配置里有源码不认识的参数（会被静默忽略）：{unknown}"
