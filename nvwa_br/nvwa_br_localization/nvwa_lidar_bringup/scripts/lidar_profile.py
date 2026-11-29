#!/usr/bin/env python3
"""雷达 profile 解析（launch 与命令行共用）。

`config_json` 支持三种写法：
  pkg://<包名>/<包内相对路径>   引用已安装包里的配置（例如 vendored 驱动的默认配置）
  <本包 config 下的相对路径>    例如 lidar/MID360_b_config.json
  /绝对路径                    自己的文件

解析结果一定校验文件存在——"配置路径写错"如果不在这里报，症状会是
"驱动启动成功但一帧点云都没有"，极难排查。
"""

from __future__ import annotations

import os
import json
import ipaddress
import sys

import yaml

PROFILES_FILENAME = "lidar_profiles.yaml"


def default_profiles_path() -> str:
    """本包 install/share 下的 profile 文件路径。"""
    try:
        from ament_index_python.packages import get_package_share_directory
    except ImportError as error:      # pragma: no cover - 只在缺 ROS 时触发
        raise RuntimeError(
            "需要 ament_index_python（先 source ROS 环境）") from error
    return os.path.join(
        get_package_share_directory("nvwa_lidar_bringup"),
        "config", PROFILES_FILENAME)


def load_profiles(path: str | None = None) -> tuple[str, dict]:
    """返回 (默认 profile 名, 全部 profile 字典)。"""
    path = path or default_profiles_path()
    if not os.path.isfile(path):
        raise FileNotFoundError(f"找不到雷达 profile 配置: {path}")
    with open(path, encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    profiles = data.get("profiles") or {}
    if not profiles:
        raise ValueError(f"{path} 里没有任何 profile")
    default = str(data.get("default_profile") or next(iter(profiles)))
    if default not in profiles:
        raise ValueError(
            f"default_profile={default!r} 不在 profile 列表里: {sorted(profiles)}")
    return default, profiles


def resolve_config_json(value: str) -> str:
    """把 profile 里的 config_json 写法解析成绝对路径，并确认存在。"""
    if not value:
        raise ValueError("config_json 为空")

    if value.startswith("pkg://"):
        from ament_index_python.packages import get_package_share_directory
        rest = value[len("pkg://"):]
        package, _, relative = rest.partition("/")
        if not package or not relative:
            raise ValueError(f"pkg:// 写法缺包名或路径: {value!r}")
        resolved = os.path.join(get_package_share_directory(package), relative)
    elif os.path.isabs(value):
        resolved = value
    else:
        # 相对路径按本包 config 目录解析
        base = os.path.dirname(default_profiles_path())
        resolved = os.path.join(base, value)

    if not os.path.isfile(resolved):
        raise FileNotFoundError(
            f"雷达配置 JSON 不存在: {resolved}\n"
            f"  （profile 里写的是 {value!r}）\n"
            f"  两台雷达切换最常见的问题就是这里指错文件。")
    return resolved


def resolve_profile(name: str | None = None,
                    path: str | None = None) -> dict:
    """取一个 profile 并把 config_json 解析成可用的绝对路径。"""
    default, profiles = load_profiles(path)
    key = name or default
    if key not in profiles:
        raise KeyError(
            f"没有名为 {key!r} 的雷达 profile，可选: {sorted(profiles)}")
    profile = dict(profiles[key])
    profile["name"] = key
    if profile.get("requires_confirmation") and profile.get("confirmed") is not True:
        raise ValueError(f"profile {key!r} 尚未确认真实 IP；先运行 scripts/c_joint_lidar_config.py")
    profile["user_config_path"] = resolve_config_json(
        str(profile.get("config_json", "")))
    if profile.get("requires_confirmation"):
        host = ipaddress.IPv4Address(profile.get("host_ip", "0.0.0.0"))
        lidar = ipaddress.IPv4Address(profile.get("lidar_ip", "0.0.0.0"))
        if host.is_unspecified or lidar.is_unspecified or host == lidar or lidar not in ipaddress.IPv4Network(f"{host}/24", strict=False):
            raise ValueError("confirmed profile still contains invalid IPs")
        with open(profile["user_config_path"], encoding="utf-8") as handle:
            data = json.load(handle)
        hosts = [v for k,v in data["Mid360s"]["host_net_info"].items() if k.endswith("_ip") and v]
        if not hosts or any(v != str(host) for v in hosts) or len(data["lidar_configs"]) != 1 or data["lidar_configs"][0]["ip"] != str(lidar):
            raise ValueError("profile and JSON IPs disagree; rerun explicit configuration")
    for field in ("frame_id", "lid_topic", "imu_topic"):
        if not profile.get(field):
            raise ValueError(f"profile {key!r} 缺少必填字段 {field}")
    return profile


def driver_parameters(profile: dict) -> list[dict]:
    """转成 livox_ros_driver2_node 的参数列表。

    与上游 launch 的字段保持同名同义，不额外发明参数。
    """
    return [
        {"xfer_format": int(profile.get("xfer_format", 4))},
        {"multi_topic": int(profile.get("multi_topic", 0))},
        {"data_src": int(profile.get("data_src", 0))},
        {"publish_freq": float(profile.get("publish_freq", 10.0))},
        {"output_data_type": int(profile.get("output_data_type", 0))},
        {"frame_id": str(profile["frame_id"])},
        {"lvx_file_path": str(profile.get("lvx_file_path", "/tmp/nvwa_test.lvx"))},
        {"user_config_path": str(profile["user_config_path"])},
        {"cmdline_input_bd_code": str(
            profile.get("cmdline_input_bd_code", "livox0000000001"))},
    ]


def main() -> int:
    """命令行自检：列出或打印某个 profile 的解析结果。"""
    import argparse
    parser = argparse.ArgumentParser(description="雷达 profile 解析与自检")
    parser.add_argument("profile", nargs="?", default=None,
                        help="要解析的 profile 名；省略则列出全部")
    parser.add_argument("--profiles-file", default=None)
    args = parser.parse_args()

    default, profiles = load_profiles(args.profiles_file)
    if args.profile is None:
        print(f"默认 profile: {default}\n")
        for key, value in profiles.items():
            mark = "*" if key == default else " "
            print(f" {mark} {key:<12} {value.get('description', '')}")
        print("\n用 `lidar_profile <名字>` 看某一项的解析结果。")
        return 0

    profile = resolve_profile(args.profile, args.profiles_file)
    print(f"profile          : {profile['name']}")
    print(f"说明             : {profile.get('description', '')}")
    print(f"frame_id         : {profile['frame_id']}")
    print(f"配置 JSON        : {profile['user_config_path']}")
    print(f"本机 IP          : {profile.get('host_ip', '未填')}")
    print(f"雷达 IP          : {profile.get('lidar_ip', '未填')}")
    print(f"点云话题         : {profile['lid_topic']}")
    print(f"IMU 话题         : {profile['imu_topic']}")

    config_text = open(profile["user_config_path"], encoding="utf-8").read()
    lidar_ip = str(profile.get("lidar_ip", ""))
    if lidar_ip and lidar_ip in config_text:
        print(f"\n✓ 配置 JSON 里确实包含雷达 IP {lidar_ip}")
    elif lidar_ip:
        # 这里只提示不报错：mixed 配置里有多台雷达，不一定是主雷达
        print(f"\n⚠ 配置 JSON 里没有出现 {lidar_ip}，确认是不是选错了文件")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (FileNotFoundError, KeyError, ValueError) as error:
        print(f"错误: {error}", file=sys.stderr)
        sys.exit(2)
