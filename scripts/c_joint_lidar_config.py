#!/usr/bin/env python3
"""Configure the explicitly selected MID360 on the robot. No network changes."""
import argparse
import ipaddress
import json
from pathlib import Path
import re
import subprocess
import tempfile
import os
import yaml

ROOT = Path(__file__).resolve().parents[1]
DIR = ROOT / "nvwa_br/nvwa_br_localization/nvwa_lidar_bringup/config"

def valid_pair(host, lidar, interfaces):
    h, l = ipaddress.IPv4Address(host), ipaddress.IPv4Address(lidar)
    if h == l or h.is_unspecified or l.is_unspecified or h.is_loopback or l.is_loopback or h.is_multicast or l.is_multicast:
        raise ValueError("host/lidar must be distinct unicast device IPs")
    if l not in ipaddress.IPv4Network(f"{h}/24", strict=False):
        raise ValueError("MID360 direct connection requires matching /24")
    for cidr in interfaces:
        iface = ipaddress.IPv4Interface(cidr)
        if iface.ip == h and l in iface.network and l not in (iface.network.network_address, iface.network.broadcast_address):
            return
    raise ValueError("host IP is not assigned to a local interface covering the lidar")

def replace_atomic(path, text):
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as f:
        f.write(text)
        tmp = f.name
    os.chmod(tmp, path.stat().st_mode & 0o777)
    os.replace(tmp, path)

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--host-ip", required=True)
    p.add_argument("--lidar-ip", required=True)
    args = p.parse_args()
    rows = json.loads(subprocess.check_output(["ip", "-j", "-4", "addr", "show"], text=True))
    cidrs = [f"{a['local']}/{a['prefixlen']}" for row in rows for a in row.get("addr_info", []) if a.get("family") == "inet"]
    valid_pair(args.host_ip, args.lidar_ip, cidrs)
    pf = DIR / "lidar_profiles.yaml"
    jf = DIR / "lidar/MID360_19_config.json"
    old = pf.read_text(encoding="utf-8")
    match = re.search(r"(?ms)^  mid360_19:\n.*?(?=^  [a-zA-Z0-9_]+:\n|\Z)", old)
    if not match:
        raise ValueError("mid360_19 profile not found")
    block = match.group()
    for key, val in [("host_ip", args.host_ip), ("lidar_ip", args.lidar_ip), ("confirmed", "true")]:
        new = val if key == "confirmed" else json.dumps(val)
        block, count = re.subn(r"(?m)^    " + key + r":.*$", "    " + key + ": " + new, block)
        if count != 1:
            raise ValueError("unexpected profile layout: " + key)
    block = re.sub(r"(?m)^    description:.*$", '    description: "MID360 19 尾号（用户确认 IP，硬件验收待测）"', block)
    text = old[:match.start()] + block + old[match.end():]
    profile = yaml.safe_load(text)["profiles"]["mid360_19"]
    if profile["host_ip"] != args.host_ip or profile["lidar_ip"] != args.lidar_ip or profile["confirmed"] is not True:
        raise ValueError("profile verification failed")
    data = json.loads(jf.read_text())
    for key, value in data["Mid360s"]["host_net_info"].items():
        if key.endswith("_ip") and value:
            data["Mid360s"]["host_net_info"][key] = args.host_ip
    data["lidar_configs"][0]["ip"] = args.lidar_ip
    replace_atomic(jf, json.dumps(data, indent=2) + "\n")
    replace_atomic(pf, text)
    print("Configured explicit IPs; hardware NOT_RUN. Rebuild nvwa_lidar_bringup if already installed.")

if __name__ == "__main__":
    main()
