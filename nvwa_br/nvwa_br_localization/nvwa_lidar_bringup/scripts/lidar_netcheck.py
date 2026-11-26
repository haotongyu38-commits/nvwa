#!/usr/bin/env python3
"""开跑之前先确认网络对得上（两个雷达切换最容易在这一步翻车）。

检查三件事：
  1. 本机有没有网卡落在雷达所在的 /24 网段
  2. 雷达 IP 能不能 ping 通
  3. （可选）驱动起来之后话题有没有数据、消息类型对不对

为什么要单独写这个：IP 配错时驱动的表现是**启动成功、日志正常、一帧点云都没有**。
没有这一步，人只会看到"RViz 是空的"，然后去怀疑驱动、怀疑点云、怀疑 TF，
实际上只是网卡没配。

退出码：0 = 全部通过；1 = 有硬性问题；2 = 参数/配置错误
"""

from __future__ import annotations

import argparse
import ipaddress
import subprocess
import sys

import lidar_profile


def _local_ipv4() -> list[tuple[str, str]]:
    """返回 [(网卡名, IPv4/掩码)]。"""
    try:
        output = subprocess.run(
            ["ip", "-o", "-4", "addr", "show"],
            capture_output=True, text=True, timeout=5, check=True).stdout
    except (OSError, subprocess.SubprocessError):
        return []
    found = []
    for line in output.splitlines():
        parts = line.split()
        if len(parts) < 4:
            continue
        # 形如: 2: eth0    inet 192.168.1.50/24 brd ...
        if "inet" not in parts:
            continue
        index = parts.index("inet")
        if index + 1 >= len(parts):
            continue
        found.append((parts[1].rstrip(":"), parts[index + 1]))
    return found


def check_subnet(host_ip: str, lidar_ip: str) -> tuple[bool, list[str]]:
    """本机是否有网卡与 host_ip 同网段，且与 lidar_ip 在同一 /24。"""
    if not host_ip:
        return True, ["未填 host_ip，跳过网段检查"]
    addresses = _local_ipv4()
    if not addresses:
        return True, ["读不到本机网卡（缺 iproute2？），跳过网段检查"]

    try:
        wanted = ipaddress.ip_address(host_ip)
    except ValueError:
        return False, [f"host_ip={host_ip!r} 不是合法 IP"]

    same_subnet = False
    for name, cidr in addresses:
        try:
            interface = ipaddress.ip_interface(cidr)
        except ValueError:
            continue
        if wanted in interface.network:
            same_subnet = True
    if not same_subnet and addresses:
        lines = [f"✗ 本机没有任何网卡覆盖 {host_ip}，当前网卡："]
        lines += [f"    {name}: {cidr}" for name, cidr in addresses]
        lines.append(f"  处理：sudo ip addr add {host_ip}/24 dev <网卡名>")
        return False, lines

    # host 与 lidar 必须在同一 /24，否则配置里的直连是连不上的
    try:
        host_net = ipaddress.ip_network(f"{host_ip}/24", strict=False)
        if ipaddress.ip_address(lidar_ip) not in host_net:
            return False, [
                f"✗ 雷达 IP {lidar_ip} 不在 {host_net} 里",
                "  Livox 直连要求本机与雷达同网段（默认 /24）",
            ]
    except ValueError:
        return False, [f"lidar_ip={lidar_ip!r} 不是合法 IP"]

    return True, [f"✓ 网段检查通过（本机 {host_ip}，雷达 {lidar_ip}）"]


def check_ping(lidar_ip: str, timeout_s: float = 2.0) -> tuple[bool, str]:
    try:
        result = subprocess.run(
            ["ping", "-c", "1", "-W", str(max(1, int(timeout_s))), lidar_ip],
            capture_output=True, text=True,
            timeout=timeout_s + 3, check=False)
    except (OSError, subprocess.SubprocessError) as error:
        return True, f"跳过 ping（{error}）"
    if result.returncode == 0:
        return True, f"✓ 雷达 {lidar_ip} 可达"
    return False, (
        f"✗ ping 不通 {lidar_ip}\n"
        "  可能原因：网线没插 / 雷达没上电 / 网卡没配 IP / 雷达 IP 不是这个")


def main() -> int:
    parser = argparse.ArgumentParser(description="雷达网络与话题自检")
    parser.add_argument("--profile", default=None, help="雷达 profile 名")
    parser.add_argument("--profiles-file", default=None)
    parser.add_argument("--skip-ping", action="store_true")
    args = parser.parse_args()

    try:
        profile = lidar_profile.resolve_profile(
            args.profile, args.profiles_file)
    except (FileNotFoundError, KeyError, ValueError) as error:
        print(f"配置错误: {error}", file=sys.stderr)
        return 2

    print(f"== 雷达自检: {profile['name']} ==")
    print(f"   说明      : {profile.get('description', '')}")
    print(f"   配置 JSON : {profile['user_config_path']}")
    print(f"   frame_id  : {profile['frame_id']}")
    print()

    problems = 0
    ok, lines = check_subnet(str(profile.get("host_ip", "")),
                             str(profile.get("lidar_ip", "")))
    for line in lines:
        print(line)
    problems += 0 if ok else 1

    if not args.skip_ping:
        ok, message = check_ping(str(profile.get("lidar_ip", "")))
        print(message)
        problems += 0 if ok else 1

    print()
    if problems:
        print(f"结论：{problems} 项未通过，先修网络再启动驱动。")
        return 1
    print("结论：网络侧通过。启动驱动后确认话题：")
    print(f"    ros2 topic hz {profile['lid_topic']}")
    print(f"    ros2 topic hz {profile['imu_topic']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
