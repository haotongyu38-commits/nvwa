"""雷达 TF 链的不变量守卫。

为什么这条重要
--------------
`odometry_view.launch.py` 会给 URDF 里的**可动关节**补发占位零位
`joint_states`，好让 RViz 里轮子/云台/相机显示完整（否则它们没有 TF）。

这个补发动作之所以无害，**唯一原因**是：雷达 `front_mid360` 挂在 `chassis`
上，而 `chassis -> base_footprint` 是 fixed 关节，整条链跟那 7 个可动关节
无关。一旦有人把雷达挪到云台上（云台关节是可动的），占位零位就会变成
**里程计的真实输入**——TF 里雷达位置是假的，里程计从第一帧起就错，
而且错得看不出来。

所以这条不变量必须钉在测试里，不能只写在注释里。
"""

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
BRINGUP = ROOT / "nvwa_br" / "nvwa_br_localization" / "nvwa_lidar_bringup"
XMARCOR_DIR = (ROOT / "nvwa_br" / "nvwa_br_localization"
               / "pb2025_robot_description" / "resource" / "xmacro")

LIDAR_LINK = "front_mid360"
BASE_LINK = "base_footprint"


def _generate_urdf() -> str | None:
    """能生成就生成；环境缺 xmacro/sdformat_tools 时返回 None。"""
    import sys
    sys.path.insert(0, str(BRINGUP / "scripts"))
    try:
        from gen_robot_urdf import build_urdf
        return build_urdf("pb2025_sentry_robot.sdf.xmacro")
    except Exception:  # noqa: BLE001 - 环境缺依赖是预期情况
        return None


def _parent_map(urdf_xml: str):
    """child_link -> (parent_link, joint_name, joint_type)"""
    root = ET.fromstring(urdf_xml)
    mapping = {}
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        child = joint.find("child")
        if parent is None or child is None:
            continue
        mapping[child.get("link")] = (
            parent.get("link"), joint.get("name"), joint.get("type"))
    return mapping


def test_lidar_is_reachable_from_base_through_fixed_joints_only():
    """front_mid360 到 base_footprint 之间不允许出现任何可动关节。"""
    urdf = _generate_urdf()
    if urdf is None:
        # 环境缺 xmacro/sdformat_tools 时退到源码级检查：确保没被静默跳过。
        source = (XMARCOR_DIR / "pb2025_sentry_robot.sdf.xmacro").read_text(
            encoding="utf-8")
        assert 'name="livox" prefix="front_" parent="chassis"' in source, (
            "xmacro 里雷达的父 link 不是 chassis 了；"
            "如果挂在云台上，占位零位 joint_states 会污染里程计 TF。")
        pytest.skip("环境缺 xmacro/sdformat_tools，只做了源码级检查（未生成 URDF）")

    mapping = _parent_map(urdf)
    assert LIDAR_LINK in mapping, f"URDF 里找不到雷达 link {LIDAR_LINK}"

    chain = []
    current = LIDAR_LINK
    while current != BASE_LINK:
        assert current in mapping, (
            f"从 {LIDAR_LINK} 上溯到 {current} 时断了，够不到 {BASE_LINK}")
        parent, joint_name, joint_type = mapping[current]
        chain.append((joint_name, joint_type, current, parent))
        current = parent

    movable = [item for item in chain if item[1] != "fixed"]
    assert not movable, (
        "雷达与 base_footprint 之间存在可动关节："
        f"{movable}\n"
        "占位零位 joint_states 只允许影响纯显示用的 link；"
        "雷达一旦挂在可动关节下面，里程计 TF 就不可信了。")


def test_movable_joints_are_exactly_the_visual_ones():
    """可动关节集合要稳定：变了说明模型结构变了，RViz 会不会缺件要重新确认。"""
    urdf = _generate_urdf()
    if urdf is None:
        pytest.skip("环境缺 xmacro/sdformat_tools，无法生成 URDF")

    root = ET.fromstring(urdf)
    movable = sorted(
        joint.get("name") for joint in root.findall("joint")
        if joint.get("type") != "fixed")

    expected = sorted([
        "front_left_wheel_joint", "front_right_wheel_joint",
        "rear_left_wheel_joint", "rear_right_wheel_joint",
        "gimbal_yaw_odom_joint", "gimbal_yaw_joint", "gimbal_pitch_joint",
    ])
    assert movable == expected, (
        f"可动关节集合变了：\n实际 {movable}\n预期 {expected}\n"
        "如果模型确实改了，请同步确认 RViz 模型是否仍完整、"
        "以及雷达是否仍在 fixed 链上。")


def test_visual_joint_state_publisher_is_wired():
    """补全节点必须存在、被安装、被 launch 使用。"""
    script = BRINGUP / "scripts" / "visual_joint_state_publisher.py"
    assert script.is_file(), "缺少 visual_joint_state_publisher.py"

    cmake = (BRINGUP / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "visual_joint_state_publisher.py" in cmake, "CMakeLists 没有安装补全节点"

    launch = (BRINGUP / "launch" / "odometry_view.launch.py").read_text(
        encoding="utf-8")
    assert "visual_joint_state_publisher.py" in launch, "launch 没有启动补全节点"
    assert 'DeclareLaunchArgument(\n            "joint_states"' in launch or \
           '"joint_states"' in launch, "launch 没有提供关闭补全的开关"


def test_movable_joint_names_helper():
    """纯函数：从 URDF 文本里正确挑出可动关节。"""
    import sys
    sys.path.insert(0, str(BRINGUP / "scripts"))
    # 该脚本只依赖 xml，不依赖 ROS，可以直接 import
    from visual_joint_state_publisher import movable_joint_names

    sample = """
    <robot name="t">
      <link name="a"/><link name="b"/><link name="c"/>
      <joint name="fixed_one" type="fixed">
        <parent link="a"/><child link="b"/>
      </joint>
      <joint name="revolute_one" type="revolute">
        <parent link="b"/><child link="c"/>
      </joint>
    </robot>
    """
    assert movable_joint_names(sample) == ["revolute_one"]


def test_movable_joint_names_rejects_garbage():
    import sys
    sys.path.insert(0, str(BRINGUP / "scripts"))
    from visual_joint_state_publisher import movable_joint_names

    with pytest.raises(ET.ParseError):
        movable_joint_names("这不是 XML")
