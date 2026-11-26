"""雷达切换配置的守卫测试（不需要 ROS 运行时）。

两个雷达切换最容易出的错，都是"能启动但没数据"的静默失败：
  * profile 指向的配置 JSON 不存在
  * frame_id 与 URDF link 对不上
  * profile 缺少必填字段

这里把它们全部前置成静态检查。
"""
from __future__ import annotations

from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
BRINGUP = ROOT / "nvwa_br" / "nvwa_br_localization" / "nvwa_lidar_bringup"
PROFILES = BRINGUP / "config" / "lidar_profiles.yaml"
VENDORED_PKG_DIR = (
    ROOT / "nvwa_br" / "nvwa_br_localization" / "livox_ros_driver2")

# 刻意留白的示例 profile：它的配置文件由用户自己放进去，
# 所以这里允许它指向一个当前不存在的文件，但要单独断言"它确实被标成占位"。
PLACEHOLDER_PROFILES = {"mid360_b"}

REQUIRED_FIELDS = ("frame_id", "lid_topic", "imu_topic", "config_json")


def _profiles() -> dict:
    return yaml.safe_load(PROFILES.read_text(encoding="utf-8"))


def test_profiles_file_exists_and_parses():
    assert PROFILES.is_file(), "雷达切换配置丢了"
    data = _profiles()
    assert data["profiles"], "profile 列表为空"


def test_default_profile_is_defined():
    data = _profiles()
    assert data["default_profile"] in data["profiles"], (
        "default_profile 指向了不存在的 profile，"
        "`ros2 launch ... lidar_driver.launch.py` 会直接失败")


@pytest.mark.parametrize("name", sorted(_profiles()["profiles"]))
def test_profile_has_required_fields(name: str):
    profile = _profiles()["profiles"][name]
    for field in REQUIRED_FIELDS:
        assert profile.get(field), f"profile {name!r} 缺少 {field}"


@pytest.mark.parametrize("name", sorted(_profiles()["profiles"]))
def test_profile_config_json_resolves(name: str):
    """配置 JSON 必须真实存在，否则驱动会"启动成功但没点云"。"""
    profile = _profiles()["profiles"][name]
    value = str(profile["config_json"])

    if value.startswith("pkg://"):
        package, _, relative = value[len("pkg://"):].partition("/")
        # 只对仓库里 vendored 的包做静态核对
        if package == "livox_ros_driver2":
            assert (VENDORED_PKG_DIR / relative).is_file(), (
                f"profile {name!r} 引用的 vendored 配置不存在: {relative}")
        return

    if name in PLACEHOLDER_PROFILES:
        assert "占位" in str(profile.get("description", "")), (
            f"profile {name!r} 的配置不存在，就必须在 description 里标明是占位示例")
        return

    resolved = (BRINGUP / "config" / value)
    assert resolved.is_file(), (
        f"profile {name!r} 的配置 JSON 不存在: {resolved}")


def test_frame_id_matches_urdf_link():
    """frame_id 必须是 URDF 里真实存在的 link 名。

    上游驱动默认 `livox_frame`，而本仓库 URDF 是 `<xmacro_block name="livox"
    prefix="front_">` + `<link name="${prefix}mid360">`，展开后为 `front_mid360`。
    用错 frame 会让 TF 链断掉，症状却是"看不见点云"，很难查。
    """
    import re

    # 注意扩展名是 .xmacro（不是 .xacro）——写错会让这个检查静默 skip，等于没测。
    sources = [path for pattern in ("*.xmacro", "*.xacro", "*.urdf", "*.sdf")
               for path in (ROOT / "nvwa_br").rglob(pattern)]
    if not sources:
        pytest.fail("仓库里找不到 URDF/xacro 来源，frame 核对无法进行")

    # 找出所有雷达 xmacro_block 的 prefix，拼出可能的 link 名
    expected = set()
    for path in sources:
        text = path.read_text(encoding="utf-8", errors="replace")
        for match in re.finditer(
                r'<xmacro_block\s+name="(\w*)"[^>]*?prefix="([^"]*)"', text):
            block_name, prefix = match.group(1), match.group(2)
            if "livox" in block_name or "mid360" in block_name:
                expected.add(f"{prefix}mid360")
    expected.add("base_footprint")      # 兜底：非雷达帧也有合法用途

    assert expected - {"base_footprint"}, (
        "没能从 URDF 里解析出雷达 link 名，检查 xmacro 结构是否变了")

    for name, profile in _profiles()["profiles"].items():
        frame = str(profile["frame_id"])
        assert frame in expected, (
            f"profile {name!r} 的 frame_id={frame!r} 不在 URDF 生成的 link 列表里: "
            f"{sorted(expected)}")


def test_placeholder_profile_is_labelled():
    for name in PLACEHOLDER_PROFILES:
        profile = _profiles()["profiles"].get(name)
        assert profile is not None, f"占位 profile {name!r} 不见了"
        assert "占位" in str(profile.get("description", ""))


def test_lidar_dir_has_guidance():
    """自有 JSON 目录要留说明，否则用户不知道该往哪放文件。"""
    guidance = BRINGUP / "config" / "lidar" / "README.md"
    assert guidance.is_file(), "config/lidar/ 缺说明文件"
    text = guidance.read_text(encoding="utf-8")
    assert "host_net_info" in text and "lidar_configs" in text, (
        "说明里要指出需要改的两处 IP，否则换雷达时还是会改错")


def test_livox_sdk_library_is_shipped():
    """vendored 驱动链接了 SDK .so 却不安装它，必须由 nvwa_lidar_bringup 补。

    缺了它的症状是干净机器上一启动就崩：
        class_loader::LibraryLoadException
        Could not load library dlopen error: liblivox_lidar_sdk_shared.so:
        cannot open shared object file: No such file or directory
        [ros2run]: Aborted

    致命之处在于**开发机看不出问题**：只要 /usr/local/lib 里碰巧有一份同名库，
    ldd 就能解析，本地怎么测都正常。所以用静态检查锁住这两处。
    """
    cmake = (BRINGUP / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "liblivox_lidar_sdk_shared.so" in cmake, (
        "CMakeLists.txt 没有把 Livox SDK 运行时库装进 install，"
        "干净机器上会 dlopen 失败")
    assert "install(FILES" in cmake, "缺少安装 SDK 库的 install 规则"

    launch = (BRINGUP / "launch" / "lidar_driver.launch.py").read_text(
        encoding="utf-8")
    assert "LD_LIBRARY_PATH" in launch, (
        "launch 没有把包的 lib 目录加进 LD_LIBRARY_PATH，"
        "驱动运行时找不到 SDK 库")


def test_livox_sdk_library_exists_for_this_arch():
    """仓库里当前架构的那份 .so 必须真实存在，否则 install 规则会落空。"""
    import platform

    machine = platform.machine().lower()
    arch = "arm64" if machine in ("aarch64", "arm64") else "amd64"
    so_path = (ROOT / "nvwa_br" / "nvwa_br_localization" / "livox_ros_driver2"
               / "Livox-SDK2" / "lib" / arch / "liblivox_lidar_sdk_shared.so")
    assert so_path.is_file(), (
        f"当前架构 ({machine}) 需要的 {so_path.name} 不在仓库里：{so_path}\n"
        f"arm64 机器请先运行 scripts/setup_livox_sdk.sh")
    assert so_path.stat().st_size > 100_000, "SDK 库文件小得不像话，可能是占位文件"
