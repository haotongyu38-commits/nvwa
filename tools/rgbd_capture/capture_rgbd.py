#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""NVWA Tower Vision R8 —— Azure Kinect RGB-D 定时采集器

一次采集保存**真正的 RGB-D**，不是只存 JPG：

    <session>/rgb/<名字>.png        8bit  彩色（无损）
    <session>/depth/<名字>.png      16bit 深度，单位毫米，**原始数值**
    <session>/camera_info.yaml      彩色 + 对齐深度的内参/畸变（同一文件两块）
    <session>/frames.jsonl          每帧的时间戳、同步误差、深度统计
    <session>/manifest.json         会话级元数据（分辨率、编码、命名、统计）

为什么深度必须是 `/depth_to_rgb/image_raw`
------------------------------------------
只有"对齐到彩色"的深度才和 RGB **同坐标系、同内参**，2D 像素才能直接反投影成
3D 点。用 `/depth/image_raw`（未对齐）取点会整体错位，而错位幅度随视场变化，
看起来像"标定不准"，实际是拿错了一路话题。

为什么按时间戳配对而不是按下标
------------------------------
RGB 与深度是两条独立话题、两个独立队列，丢一帧就永久错位。这里的做法是：
**每个采集节拍到来后，取第一个 stamp 不早于节拍的 RGB，再在深度缓冲里挑
|Δt| 最小的那一帧**，并且要求 |Δt| ≤ --max-sync-dt（默认 50 ms）。超差的配对
直接跳过并计入 skipped，而不是硬凑一对去污染数据集。

命名（你要改的就是这几项）
--------------------------
默认文件名 = `{prefix}{index:05d}`，即 prefix="" + index=1 → `00001.png`
    --prefix rr_            → `rr_00001.png`
    --start-index 501       → 从 `rr_00501.png` 开始
    --name-format '{prefix}{index:04d}_{stamp_s}'   → 自定义模板
模板可用字段：prefix, index, index5, label, session, stamp_s, stamp_ns, clock
    --dry-run 可以先不接相机，把前若干个文件名打出来看对不对

常用命令
--------
    # 0.2 s 一帧、连续拍到按 Ctrl-C（最常用）
    ./capture.sh --session RR_aligned_001 --prefix rr_ --interval 0.2

    # 拍 120 张就自动停
    ./capture.sh --session RR_aligned_001 --prefix rr_ --count 120

    # 指定输出目录、起始编号
    ./capture.sh --out /data/workspace/nvwa_update/r8/raw/sessions \
                 --session RR_misaligned_001 --prefix rr_ --start-index 51

    # 同时录一份 rosbag（保留全速原始流，便于复算）
    ./capture.sh --session RR_aligned_001 --prefix rr_ --bag

    # 预览窗口（有图形界面时）
    ./capture.sh --session test_001 --prefix t_ --preview

前置条件：Azure Kinect 驱动已经在跑（本脚本只订阅，不启动相机）

    source /opt/ros/humble/setup.bash
    source /data/RGBD/azure_kinect_ws/install/setup.bash
    ros2 launch azure_kinect_ros_driver driver.launch.py \
        color_resolution:=720P fps:=15 depth_mode:=WFOV_UNBINNED \
        point_cloud:=false rgb_point_cloud:=false
    # point_cloud / rgb_point_cloud 必须同时 false，只写一个会让 SDK 拒绝配置、
    # 相机根本不出图（驱动日志里才报 Incompatible options）。
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import signal
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

# 仓库根：.../nvwa_update/r8/capture/capture_rgbd.py -> .../nvwa_update
_HERE = Path(__file__).resolve()
# 正常布局是 <repo>/r8/capture/capture_rgbd.py；脚本被单独拷走时退化到自身目录，
# 免得一运行就 IndexError，让人以为是采集坏了。
REPO_ROOT = _HERE.parents[2] if len(_HERE.parents) > 2 else _HERE.parent

# ============================== 改这里 ==============================
# 目录名和文件名**只在这一块改**，改完不用动命令行。
# 命令行同名参数（--out / --session / --prefix / --name-format / --start-index）
# 优先级更高：临时换个名字就在命令里写，长期默认才改这里。

#: 数据集根目录。每个 session 是它下面的一个子目录：
#:   <根目录>/<session>/rgb/*.png、depth/*.png
DEFAULT_OUT = REPO_ROOT / "r8" / "raw" / "sessions"

#: session（子目录）名。留空 = 自动用时间戳（如 20251122_162130）
DEFAULT_SESSION = ""

#: 文件名前缀，可留空
DEFAULT_PREFIX = ""

#: 文件名模板（不含扩展名）。可用字段：
#:   {prefix} {index} {index5} {label} {session} {stamp_s} {stamp_ns} {clock}
#: 例：
#:   {prefix}{index:05d}              -> rr_00001
#:   {session}_{index:05d}            -> RR_aligned_001_00001
#:   {prefix}{index:04d}_{label}      -> rr_0001_RR_aligned
#:   {stamp_s}_{index:04d}            -> 1795335635_0001
DEFAULT_NAME_FORMAT = "{prefix}{index:05d}"

#: 起始编号。None = 自动接续（目录里已有数据就往后接，永不覆盖）
DEFAULT_START_INDEX = None
# ====================================================================

DEFAULT_RGB_TOPIC = "/rgb/image_raw"          # 驱动原生彩色话题
DEFAULT_DEPTH_TOPIC = "/depth_to_rgb/image_raw"  # 对齐到彩色的深度（毫米）
DEFAULT_INFO_TOPIC = "/rgb/camera_info"
DEFAULT_DEPTH_INFO_TOPIC = "/depth_to_rgb/camera_info"

SCHEMA = "nvwa.r8.capture.session/1"

# 名称模板允许的字段
NAME_FIELDS = ("prefix", "index", "index5", "label", "session",
               "stamp_s", "stamp_ns", "clock")


# --------------------------------------------------------------------------- #
# 采集 profile：按"塔结构"一键切换命名
# --------------------------------------------------------------------------- #
PROFILES_PATH = Path(__file__).resolve().parent / "profiles.yaml"


def load_profiles(path: Path = PROFILES_PATH) -> Dict[str, Any]:
    """读 profiles.yaml。文件缺失时返回空表而不是崩 —— 采集不该因为这个起不来。"""
    try:
        import yaml

        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except FileNotFoundError:
        return {}
    except Exception as exc:  # noqa: BLE001
        print(f"[警告] 读不了 {path}：{exc}；--profile 不可用", flush=True)
        return {}
    return data.get("profiles") or {}


SCENARIOS_PATH = Path(__file__).resolve().parent / "scenarios.yaml"


def load_scenarios(path: Path = SCENARIOS_PATH) -> Dict[str, Any]:
    try:
        import yaml

        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except FileNotFoundError:
        return {}
    except Exception as exc:  # noqa: BLE001
        print(f"[警告] 读不了 {path}：{exc}；--scenario 不可用", flush=True)
        return {}
    return data


def _scenario_rows(data: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    rows: Dict[str, Dict[str, Any]] = {}
    for s in data.get("scenarios") or []:
        rows[str(s["sid"]).upper()] = s
        rows[str(s["key"]).upper()] = s
    return rows


def print_scenarios(data: Dict[str, Any]) -> None:
    rows = data.get("scenarios") or []
    if not rows:
        print(f"没有采集计划（{SCENARIOS_PATH} 不存在）。\n"
              "生成：python3 ../taxonomy/capture_plan.py --emit")
        return
    total = data.get("total_budget") or sum(r["budget"] for r in rows)
    print(f"共 {len(rows)} 个采集场景，总预算 {total} 张（YOLO 训练类别仍只有 3 类）\n")
    print(f"  {'ID':4s} {'场景':20s} {'预算':>5s} {'每格':>4s}  说明")
    print("  " + "-" * 92)
    for r in rows:
        print(f"  {r['sid']:4s} {r['title']:20s} {r['budget']:5d} "
              f"{r['per_view_target']:4d}  {('跨结构 ' if r.get('cross_cutting') else '')}"
              f"{str(r.get('note') or '')[:50]}")
    print("\n  用法： ./capture.sh --scenario S04 --view left30:low")
    print("  进度： python3 ../taxonomy/capture_plan.py --progress")


def apply_scenario(args: argparse.Namespace, data: Dict[str, Any]) -> None:
    """把采集场景套到 args 上。命令行显式值优先。"""
    rows = _scenario_rows(data)
    row = rows.get(str(args.scenario).strip().upper())
    if row is None:
        import difflib

        near = difflib.get_close_matches(str(args.scenario).upper(), list(rows), n=3, cutoff=0.4)
        hint = ("\n  是不是要写：" + "、".join(near)) if near else ""
        raise SystemExit(f"未知采集场景 {args.scenario!r}{hint}\n  用 --list-scenarios 看 15 个场景")
    overridden = []
    for field_name, value in (("session", row.get("session")),
                              ("prefix", row.get("prefix")),
                              ("label", row.get("session_stem") or row.get("sid"))):
        if getattr(args, field_name):
            overridden.append(field_name)
        else:
            setattr(args, field_name, value)

    # 不给 --view：认为是一次连拍（人绕着塔走位），记 mode=roam。
    # 逐格记录仍支持（--view left30:low），用于抽查或补拍。
    view = parse_view(args.view, data) if args.view else {"mode": "roam"}
    args.scenario_info = {"sid": row["sid"], "key": row["key"], "title": row["title"],
                          "budget": row["budget"], "maps_to": row.get("maps_to") or [],
                          "per_view_target": row["per_view_target"], "view": view}
    if not args.view and int(getattr(args, "count", 0) or 0) == 0:
        args.count = int(row["budget"])          # 一次连拍这么多张
        print(f"[信息] 一次连拍 {row['budget']} 张（不写 --count 时按场景预算）")
    print(f"[信息] 场景 {row['sid']} {row['title']}：session={args.session} "
          f"prefix={args.prefix} label={args.label}"
          + (f"（命令行已覆盖 {overridden}）" if overridden else ""))
    if args.view:
        print(f"[信息] 机位 {args.view}；本格建议 {row['per_view_target']} 张")
    else:
        print("[信息] 走位模式：边拍边绕塔走一圈（正对→左30→左60→右60→右30），"
              "每个角度停稳 1 秒")
    if row.get("note"):
        print(f"[信息] 要点：{row['note']}")


def parse_view(text: str, data: Dict[str, Any]) -> Dict[str, str]:
    """'left30:low' -> {'yaw':'left30','pitch':'low'}；只给 yaw 也行。"""
    grid = (data.get("view_grid") or {})
    yaws = {str(v["key"]).lower() for v in grid.get("yaw") or []}
    pitches = {str(v["key"]).lower() for v in grid.get("pitch") or []}
    parts = [p.strip().lower() for p in str(text).replace("/", ":").split(":")]
    out: Dict[str, str] = {}
    if parts and parts[0]:
        if yaws and parts[0] not in yaws:
            raise SystemExit(f"--view 的偏航 {parts[0]!r} 不认识；可选 {sorted(yaws)}")
        out["yaw"] = parts[0]
    if len(parts) > 1 and parts[1]:
        if pitches and parts[1] not in pitches:
            raise SystemExit(f"--view 的俯仰 {parts[1]!r} 不认识；可选 {sorted(pitches)}")
        out["pitch"] = parts[1]
    return out


def print_profiles(profiles: Dict[str, Any]) -> None:
    if not profiles:
        print(f"没有可用 profile（{PROFILES_PATH} 不存在或为空）。\n"
              "生成：python3 ../taxonomy/tower_taxonomy.py --emit-profiles")
        return
    structures = [k for k in profiles if not k.startswith("_")]
    extras = [k for k in profiles if k.startswith("_")]
    print(f"共 {len(structures)} 个塔结构 profile（+{len(extras)} 个负样本批次）\n")
    print(f"  {'profile':28s} {'session':30s} {'prefix':16s} 说明")
    print(f"  {'-' * 28} {'-' * 30} {'-' * 16} {'-' * 40}")
    for name in structures + extras:
        body = profiles[name]
        print(f"  {name:28s} {str(body.get('session', '')):30s} "
              f"{str(body.get('prefix', '')):16s} {body.get('notes', '')}")
    print("\n用法： ./capture.sh --profile RR_TOP_R --count 120")


def apply_profile(args: argparse.Namespace, profiles: Dict[str, Any]) -> None:
    """把 profile 的命名套到 args 上。**命令行显式给的值优先**，不被覆盖。"""
    body = profiles.get(args.profile)
    if body is None:
        import difflib

        near = difflib.get_close_matches(args.profile, list(profiles), n=3, cutoff=0.4)
        hint = ("\n  是不是要写：" + "、".join(near)) if near else ""
        raise SystemExit(f"未知 profile {args.profile!r}{hint}\n"
                         f"  用 --list-profiles 看全部 {len(profiles)} 个")
    overridden = []
    for key, field_name in (("session", "session"), ("prefix", "prefix"), ("label", "label")):
        if getattr(args, field_name):
            overridden.append(field_name)
        else:
            setattr(args, field_name, body.get(key, ""))
    args.profile_expected = body.get("expected")
    print(f"[信息] profile {args.profile}：session={args.session} prefix={args.prefix} "
          f"label={args.label}" + (f"（命令行已覆盖 {overridden}）" if overridden else ""))
    if body.get("notes"):
        print(f"[信息] 应拍到：{body['notes']}")


# --------------------------------------------------------------------------- #
# 图像解码
# --------------------------------------------------------------------------- #
def decode_color(msg: Any) -> np.ndarray:
    """sensor_msgs/Image -> HxWx3 uint8 **BGR**（cv2.imwrite 的顺序）。"""
    enc = str(msg.encoding).lower()
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    buf = np.frombuffer(memoryview(msg.data), dtype=np.uint8)

    if enc in ("bgra8", "rgba8"):
        need = step * h
        if buf.size < need:
            raise ValueError(f"彩色数据长度不足：{buf.size} < {need}")
        arr = buf[:need].reshape(h, step)[:, : w * 4].reshape(h, w, 4)
        if enc == "bgra8":
            return np.ascontiguousarray(arr[:, :, :3])
        return np.ascontiguousarray(arr[:, :, [2, 1, 0]])
    if enc in ("rgb8", "bgr8"):
        need = step * h
        if buf.size < need:
            raise ValueError(f"彩色数据长度不足：{buf.size} < {need}")
        arr = buf[:need].reshape(h, step)[:, : w * 3].reshape(h, w, 3)
        if enc == "bgr8":
            return np.ascontiguousarray(arr)
        return np.ascontiguousarray(arr[:, :, ::-1])
    if enc in ("mono8", "8uc1"):
        need = step * h
        g = buf[:need].reshape(h, step)[:, :w]
        return np.ascontiguousarray(np.repeat(g[:, :, None], 3, axis=2))
    raise ValueError(f"不认识的彩色编码：{msg.encoding}（期望 bgra8/rgb8/bgr8/mono8）")


def decode_depth_mm(msg: Any) -> Tuple[np.ndarray, str]:
    """sensor_msgs/Image -> (HxW uint16 毫米, 原始编码说明)。"""
    enc = str(msg.encoding).lower()
    h, w, step = int(msg.height), int(msg.width), int(msg.step)

    if enc in ("16uc1", "mono16", "16sc1"):
        raw = np.frombuffer(memoryview(msg.data), dtype=np.uint16)
        need = (step // 2) * h
        if raw.size < need:
            raise ValueError(f"深度数据长度不足：{raw.size} < {need}")
        arr = raw[:need].reshape(h, step // 2)[:, :w]
        return np.ascontiguousarray(arr, dtype=np.uint16), "16UC1(mm)"
    if enc == "32fc1":
        raw = np.frombuffer(memoryview(msg.data), dtype=np.float32)
        need = (step // 4) * h
        if raw.size < need:
            raise ValueError(f"深度数据长度不足：{raw.size} < {need}")
        arr = raw[:need].reshape(h, step // 4)[:, :w].astype(np.float64)
        mm = np.nan_to_num(arr * 1000.0, nan=0.0, posinf=0.0, neginf=-1.0)
        mm = np.clip(mm, 0, 65535).astype(np.uint16)
        return np.ascontiguousarray(mm), "32FC1(m)->uint16(mm)"
    raise ValueError(f"不认识的深度编码：{msg.encoding}（期望 16UC1 或 32FC1）")


def depth_stats(mm: np.ndarray) -> Dict[str, Any]:
    """深度健全性统计。0 表示该像素无回波（Kinect 的无效值）。"""
    total = mm.size
    valid = mm[mm > 0]
    if valid.size == 0:
        return {"valid_ratio": 0.0, "min": 0, "max": 0, "median": 0}
    return {
        "valid_ratio": round(float(valid.size) / total, 4),
        "min": int(valid.min()),
        "max": int(valid.max()),
        "median": int(np.median(valid)),
    }


def camera_info_dict(info: Any) -> Dict[str, Any]:
    if info is None:
        return {}
    return {
        "frame_id": str(info.header.frame_id),
        "width": int(info.width),
        "height": int(info.height),
        "distortion_model": str(info.distortion_model),
        "d": [float(v) for v in info.d],
        "k": [float(v) for v in info.k],
        "r": [float(v) for v in info.r],
        "p": [float(v) for v in info.p],
        "binning_x": int(info.binning_x),
        "binning_y": int(info.binning_y),
        "roi": {
            "x_offset": int(info.roi.x_offset),
            "y_offset": int(info.roi.y_offset),
            "height": int(info.roi.height),
            "width": int(info.roi.width),
            "do_rectify": bool(info.roi.do_rectify),
        },
    }


# --------------------------------------------------------------------------- #
# 参数
# --------------------------------------------------------------------------- #
def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="NVWA R8 Azure Kinect RGB-D 定时采集（RGB + 毫米级对齐深度 + 内参）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="示例：./capture.sh --session RR_aligned_001 --prefix rr_ --interval 0.2 --count 120",
    )
    g = p.add_argument_group("输出与命名")
    g.add_argument("--out", default=str(DEFAULT_OUT),
                   help=f"输出根目录（默认 {DEFAULT_OUT}）")
    g.add_argument("--session", default=DEFAULT_SESSION,
                   help="会话子目录名；不填则用 日期_时间 自动生成")
    g.add_argument("--label", default="",
                   help="自由标签，会写进 manifest，可用 {label} 进文件名，如 RR_aligned")
    g.add_argument("--prefix", default=DEFAULT_PREFIX,
                   help="文件名前缀，例如 rr_  ->  rr_00001.png")
    g.add_argument("--start-index", type=int, default=DEFAULT_START_INDEX,
                   help="起始编号（默认 1；若该会话已有文件则自动接着最大编号往后）")
    g.add_argument("--name-format", default=DEFAULT_NAME_FORMAT,
                   help="文件名模板，默认 {prefix}{index:05d}；可用字段：" + ", ".join(NAME_FIELDS))
    g.add_argument("--profile", default=None, metavar="NAME",
                   help="按塔结构名一键切换整套命名（见 --list-profiles），"
                        "如 RR_TOP_MIXED_RED_POS_X；等价于同时设 --session/--prefix/--label")
    g.add_argument("--list-profiles", action="store_true",
                   help="列出全部塔结构 profile（30 类）后退出（不连相机）")
    g.add_argument("--scenario", default=None, metavar="SID",
                   help="按**采集场景**切换（15 组，推荐日常用），如 S04 或 RR；"
                        "见 --list-scenarios")
    g.add_argument("--list-scenarios", action="store_true",
                   help="列出 15 个采集场景与预算后退出（不连相机）")
    g.add_argument("--view", default=None, metavar="YAW[:PITCH]",
                   help="本次拍摄的机位格子，如 left30:low；只给 yaw 也行。"
                        "记进 manifest 以便统计角度覆盖")
    g.add_argument("--color-format", choices=("png", "jpg"), default="png",
                   help="彩色保存格式（默认 png 无损；jpg 便于快速预览）")
    g.add_argument("--jpeg-quality", type=int, default=95, help="--color-format jpg 时的质量")
    g.add_argument("--png-level", type=int, default=1, choices=(0, 1, 2, 3, 4, 5, 6),
                   help="PNG 压缩级别，默认 1（无损且快；0 最快最大，3 慢约 3 倍）")
    g.add_argument("--depth-preview", action="store_true",
                   help="额外存一份伪彩深度图（仅给人看，**不可**用于测距）")

    g = p.add_argument_group("采集节拍")
    g.add_argument("--interval", type=float, default=0.2,
                   help="采集间隔秒，默认 0.2 (5 Hz)")
    g.add_argument("--count", type=int, default=0,
                   help="采集张数，0 = 一直拍到 Ctrl-C")
    r = p.add_argument_group("参考系 / 位姿（R8 不使用 AprilTag）")
    r.add_argument("--ref-frame", choices=("table_edge", "map", "jig", "unknown"),
                   default="table_edge",
                   help="塔参考系来源：table_edge=桌面/建塔区固定边缘（采集默认）、"
                        "map=雷达 map 坐标系（比赛阶段）、jig=夹具、unknown=不可靠")
    r.add_argument("--ref-yaw-deg", type=float, default=None,
                   help="相机光轴相对参考系 +X 的偏航角（度，逆时针为正）；"
                        "给了 --view 会自动按机位推出")
    r.add_argument("--camera-height", type=float, default=None, metavar="M",
                   help="相机高度（米），记录用")
    r.add_argument("--standoff", type=float, default=None, metavar="M",
                   help="相机到塔的水平距离（米），记录用")
    r.add_argument("--map-pose", default=None, metavar="x,y,yaw",
                   help="雷达 map 坐标系下的机器人位姿，比赛阶段用")

    g.add_argument("--quality-gate", choices=("auto", "on", "off"), default="auto",
                   help="落盘门控：auto=按场景自动开（默认），on=强制开，off=关掉存全部。"
                        "开启时构图不合格的帧**不落盘**（占屏高 40~72%%、四边不裁、要能看到块）")
    g.add_argument("--warmup", type=float, default=1.0,
                   help="开始前的预热秒数（丢掉自动曝光不稳的头几帧），默认 1.0")

    g = p.add_argument_group("话题与同步")
    g.add_argument("--rgb-topic", default=DEFAULT_RGB_TOPIC)
    g.add_argument("--depth-topic", default=DEFAULT_DEPTH_TOPIC)
    g.add_argument("--info-topic", default=DEFAULT_INFO_TOPIC)
    g.add_argument("--depth-info-topic", default=DEFAULT_DEPTH_INFO_TOPIC)
    g.add_argument("--max-sync-dt", type=float, default=0.05,
                   help="RGB 与深度允许的最大时间差（秒），默认 0.05")
    g.add_argument("--max-age", type=float, default=0.30,
                   help="允许复用多久以内收到的帧（秒）。相机抖动时靠它保住节拍，默认 0.30")
    g.add_argument("--debug-timing", action="store_true",
                   help="打印每帧的等待/解码/落盘耗时，用于定位节拍偏慢")
    g.add_argument("--wait-frame", type=float, default=20.0,
                   help="启动阶段等待首帧的最长秒数，默认 20")
    g.add_argument("--qos", choices=("auto", "reliable", "best_effort"), default="auto",
                   help="图像订阅 QoS。默认 auto：先 reliable，4 秒收不到帧再自动退回 best_effort。\n"
                        "Azure Kinect 驱动是 reliable + depth 1 发布，用 best_effort 订阅实测只能收到\n"
                        "3~6 Hz（15 Hz 里丢一大半），必须用 reliable —— 这是本项目最容易踩的坑")
    g.add_argument("--qos-depth", type=int, default=30,
                   help="订阅队列深度（同时决定内部缓冲帧数），默认 30；相机抖动大就加大")

    g = p.add_argument_group("其它")
    g.add_argument("--bag", action="store_true", help="同时用 ros2 bag 录一份原始流到 <session>/bag")
    g.add_argument("--preview", dest="preview", action="store_true", default=None,
                   help="弹出实时取景窗口对角度（默认：有 DISPLAY 就自动开）")
    g.add_argument("--no-preview", dest="preview", action="store_false",
                   help="强制关闭取景窗口（ssh 无图形界面时用）")
    g.add_argument("--preview-hz", type=float, default=30.0,
                   help="取景刷新率，默认 30 Hz（独立于采集节拍）")
    g.add_argument("--preview-scale", type=float, default=0.5,
                   help="取景画面缩放，默认 0.5（1280x720 -> 640x360，左右两幅并排）")
    g.add_argument("--preview-dump", default=None, metavar="PATH",
                   help="把取景画面持续写到这个文件（无显示器时用 scp/浏览器看）")
    g.add_argument("--dry-run", action="store_true",
                   help="不连相机，只按命名规则打印文件名（检查命名用）")
    return p.parse_args(argv)


# --------------------------------------------------------------------------- #
# 命名 / 目录
# --------------------------------------------------------------------------- #
def build_name(fmt: str, args: argparse.Namespace, session: str, index: int,
               stamp_s: float = 0.0) -> str:
    fields = {
        "prefix": args.prefix,
        "index": index,
        "index5": f"{index:05d}",
        "label": args.label,
        "session": session,
        "stamp_s": f"{stamp_s:.6f}",
        "stamp_ns": int(round(stamp_s * 1e9)),
        "clock": datetime.fromtimestamp(stamp_s).strftime("%H%M%S.%f")[:-3] if stamp_s else "000000.000",
    }
    try:
        return fmt.format(**fields)
    except KeyError as exc:
        raise SystemExit(
            f"--name-format 里有未知字段 {exc}；可用字段：" + ", ".join(NAME_FIELDS)
        ) from None


def next_free_index(rgb_dir: Path, args: argparse.Namespace, session: str) -> int:
    """扫描已有文件，返回可安全使用的下一个编号（避免覆盖旧数据）。"""
    if args.start_index is not None:
        return args.start_index
    if not rgb_dir.is_dir():
        return 1
    try:
        probe = [build_name(args.name_format, args, session, i) for i in range(1, 20000)]
    except SystemExit:
        return 1
    existing = {p.stem for p in rgb_dir.glob("*.png")} | {p.stem for p in rgb_dir.glob("*.jpg")}
    if not existing:
        return 1
    idx = 1
    for i, stem in enumerate(probe, start=1):
        if stem not in existing:
            idx = i
            break
    else:
        idx = len(probe) + 1
    return idx


# --------------------------------------------------------------------------- #
# 实时取景（对角度用）
# --------------------------------------------------------------------------- #
class LiveState:
    """采集主循环与取景线程之间共享的只读状态。

    取景必须能独立于采集节拍刷新：0.2 s 才动一下的画面没法用来对角度，
    所以取景区跑自己的循环（~30 Hz），只从采集线程读最新帧的引用。
    """

    def __init__(self) -> None:
        self.session = ""
        self.captured = 0
        self.index = 0
        self.next_name = ""
        self.last_dt_ms = float("nan")
        self.last_age_ms = float("nan")
        self.median_mm = 0
        self.valid_pct = 0.0
        self.center_mm = 0
        self.request_capture = False    # 按 s：立刻补拍一张
        self.paused = False             # 按 p：暂停/继续采集
        self.stop = False               # 按 q：整体退出
        self.gui_ok = True              # 窗口创建失败后会置 False


def _depth_color_fast(mm: np.ndarray, lo: float = 200.0, hi: float = 3000.0) -> np.ndarray:
    """快速伪彩：固定量程映射，不用百分位（百分位每帧要几毫秒，取景耗不起）。

    只给人眼看远近，**任何测距都必须读 16bit 原始 PNG**。
    """
    import cv2

    norm = np.clip((mm.astype(np.float32) - lo) / max(hi - lo, 1.0) * 255.0, 0, 255).astype(np.uint8)
    norm[mm == 0] = 0
    return cv2.applyColorMap(norm, cv2.COLORMAP_JET)


def _draw_framing_guide(img: np.ndarray, cv2) -> None:
    """在彩色预览上画色块外框 + 占屏高判定。

    这是把"拍完体检才发现太近"提前到拍摄当下 —— 前两批数据都是这个原因废的。
    """
    h, w = img.shape[:2]
    small = cv2.resize(img, (w // 2, h // 2), interpolation=cv2.INTER_NEAREST)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 90, 60), (10, 255, 255)) | \
        cv2.inRange(hsv, (170, 90, 60), (180, 255, 255)) | \
        cv2.inRange(hsv, (100, 90, 60), (130, 255, 255))
    ys, xs = np.where(mask > 0)
    if xs.size < 500:                     # 画面里没有方块，没什么可提示的
        return
    bb = _object_bbox(mask)
    if bb is None:
        return
    x0, y0, x1, y1 = [v * 2 for v in bb]   # small 图坐标 -> 原图坐标
    ratio = (y1 - y0) / float(h)
    bottom_out = y1 >= h - 6

    # 阈值与门控 frame_gate 保持一致：这里显示"会存"，就一定真的会存
    lo, hi = 0.40, 0.72
    edge_cut = bottom_out or y0 <= 4 or x0 <= 4 or x1 >= w - 4
    if ratio > hi:
        color, msg = (0, 0, 255), f"TOO CLOSE {ratio:.0%} -> SKIP"
    elif ratio < lo:
        color, msg = (0, 200, 220), f"TOO FAR {ratio:.0%} -> SKIP"
    elif edge_cut:
        color, msg = (0, 0, 255), f"EDGE CUT {ratio:.0%} -> SKIP"
    else:
        color, msg = (0, 220, 0), f"OK {ratio:.0%} -> SAVING"

    cv2.rectangle(img, (x0, y0), (x1, y1), color, 2)
    # 上限参考线：物体上下沿超过这条线就该退后
    for frac in (0.10, 0.90):
        cv2.line(img, (0, int(h * frac)), (w, int(h * frac)), (60, 60, 200), 1, cv2.LINE_AA)
    cv2.putText(img, msg, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, msg, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2, cv2.LINE_AA)


# --------------------------------------------------------------------------- #
# 落盘门控：不合格的帧**不存**
# --------------------------------------------------------------------------- #
class GateConfig:
    """落盘前的构图门控。

    为什么做成硬门控而不是"拍完再挑"：挑帧只能救回一部分，而且人要逐张过。
    不合格的帧根本不该进目录 —— 存下来的每一张都必须是能标注的。

    阈值和 evaluation/inspect_batch.py 是同一套（那边放宽一点做批次统计，
    这边收紧一点做逐帧放行），所以"门控存下来的"必然"体检能过"。
    """

    def __init__(self, mode: str = "auto", min_ratio: float = 0.40,
                 max_ratio: float = 0.72, margin_px: int = 4,
                 require_detect: bool = True) -> None:
        self.mode = mode
        self.enabled = mode != "off"
        self.min_ratio = min_ratio
        self.max_ratio = max_ratio
        self.margin_px = margin_px
        self.require_detect = require_detect
        self.reasons: Dict[str, int] = {}      # 拒绝原因直方图，写进 manifest

    def note_reject(self, why: str) -> None:
        self.reasons[why] = self.reasons.get(why, 0) + 1

    def as_dict(self) -> Dict[str, Any]:
        return {"mode": self.mode, "enabled": self.enabled,
                "min_ratio": self.min_ratio, "max_ratio": self.max_ratio,
                "margin_px": self.margin_px, "require_detect": self.require_detect,
                "rejects": dict(self.reasons)}


def _object_bbox(mask: np.ndarray) -> Optional[tuple]:
    """从颜色掩膜里取"那个塔"的外框，而不是整幅图里所有红色像素的外框。

    为什么不能直接取全部像素的 bounding box：背景里只要有一个红盒子，
    外框就会被撑到整幅图，占屏高永远 100%，门控永远不放行，
    人会以为相机坏了。
    做法：以最大连通域当种子，把与它在竖直方向相邻（同一座塔的上下层）
    且横向重叠的连通域并进来；远处另一个红物体横向/纵向都不挨着，不会被算进来。
    """
    import cv2

    h, w = mask.shape[:2]
    n, _lab, stats, _cent = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if n <= 1:
        return None
    comps = [tuple(int(v) for v in stats[i]) for i in range(1, n)
             if stats[i][4] >= max(400, int(0.0015 * h * w))]   # (x, y, w, h, area)
    if not comps:
        return None

    seed = max(comps, key=lambda c: c[4])
    x0, y0 = seed[0], seed[1]
    x1, y1 = seed[0] + seed[2], seed[1] + seed[3]
    gap = int(0.15 * h)

    grown = True
    while grown:
        grown = False
        for c in comps:
            cx0, cy0 = c[0], c[1]
            cx1, cy1 = c[0] + c[2], c[1] + c[3]
            overlap_x = min(x1, cx1) - max(x0, cx0)
            if overlap_x < 0.5 * min(c[2], max(1, x1 - x0)):
                continue                                  # 横向不挨着：另一个物体
            near_y = cy0 <= y1 + gap and cy1 >= y0 - gap
            if not near_y:
                continue                                  # 纵向离得远：另一个物体
            nx0, ny0 = min(x0, cx0), min(y0, cy0)
            nx1, ny1 = max(x1, cx1), max(y1, cy1)
            if (nx0, ny0, nx1, ny1) != (x0, y0, x1, y1):
                x0, y0, x1, y1 = nx0, ny0, nx1, ny1
                grown = True
    return x0, y0, x1, y1


def frame_gate(bgr: np.ndarray, gate: GateConfig) -> tuple:
    """单帧能否落盘。返回 (ok, 原因, 占屏高)。

    判据顺序有意为之：先"画面里有没有块"，再"太大/太小"，最后"有没有被裁"——
    这样人看到的提示永远是最该先解决的那一条。
    """
    import cv2

    h, w = bgr.shape[:2]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 90, 60), (10, 255, 255)) | \
        cv2.inRange(hsv, (170, 90, 60), (180, 255, 255)) | \
        cv2.inRange(hsv, (100, 90, 60), (130, 255, 255))
    if mask.any():
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    ys, xs = np.where(mask > 0)
    if xs.size < 2000:
        if not gate.require_detect:
            return True, "", 0.0
        return False, "画面里没找到红/蓝方块", 0.0

    bb = _object_bbox(mask)
    if bb is None:                      # 连通域太小，当成没检测到
        if not gate.require_detect:
            return True, "", 0.0
        return False, "画面里没找到红/蓝方块", 0.0
    x0, y0, x1, y1 = bb
    ratio = (y1 - y0) / float(h)
    if ratio > gate.max_ratio:
        return False, f"太近（占屏 {ratio:.0%}，要 {gate.min_ratio:.0%}~{gate.max_ratio:.0%}）", ratio
    if ratio < gate.min_ratio:
        return False, f"太远（占屏 {ratio:.0%}，要 {gate.min_ratio:.0%}~{gate.max_ratio:.0%}）", ratio
    if y1 >= h - gate.margin_px:
        return False, "底角出画（塔底接缝没进画面）", ratio
    if y0 <= gate.margin_px:
        return False, "塔顶出画（顶端被裁）", ratio
    if x0 <= gate.margin_px or x1 >= w - gate.margin_px:
        return False, "左右边被裁", ratio
    return True, "", ratio


#: 机位 key -> 相机光轴相对参考系 +X 的偏航角（逆时针为正，左转为正）
YAW_DEG = {"front": 0.0, "left30": 30.0, "right30": -30.0,
           "left60": 60.0, "right60": -60.0}


def build_reference(args: argparse.Namespace) -> Dict[str, Any]:
    """记录"这次是相对哪个参考系、什么位姿拍的"。

    R8 不用 AprilTag，所以塔参考系的来源人必须明确写下来：
      TABLE_EDGE 采集阶段用桌面/建塔区固定边缘
      MAP        比赛阶段用雷达 map 坐标系 + 相机外参
      JIG        夹具/限位块定方向
      UNKNOWN    不知道 -> 下游一律不输出混色面朝向
    逐帧位姿在手持走位时是拿不到的，这里是**会话级**记录，别把它当逐帧真值。
    """
    view = getattr(args, "view", None) or {}
    yaw = getattr(args, "ref_yaw_deg", None)
    if yaw is None and isinstance(view, dict):
        yaw = YAW_DEG.get(str(view.get("yaw") or "").lower())
    return {
        "ref_frame": str(getattr(args, "ref_frame", "table_edge")).upper(),
        "yaw_deg": yaw,
        "yaw_key": view.get("yaw") if isinstance(view, dict) else None,
        "pitch_key": view.get("pitch") if isinstance(view, dict) else None,
        "height_m": getattr(args, "camera_height", None),
        "standoff_m": getattr(args, "standoff", None),
        "map_pose": getattr(args, "map_pose", None),
        "granularity": "session",
        "note": "手持走位无逐帧位姿；ref_frame=MAP 时以雷达 map 位姿为准",
    }


def build_gate(args: argparse.Namespace) -> GateConfig:
    """按场景调整门控：空场景不要求有块，遮挡场景放宽下限。"""
    mode = getattr(args, "quality_gate", "auto") or "auto"
    gate = GateConfig(mode=mode)
    info = getattr(args, "scenario_info", None) or {}
    sid = str(info.get("sid") or "")
    if mode == "off":
        gate.enabled = False
    elif sid == "S15":                 # 负样本场景：桌上本来就不该有塔
        if mode == "on":
            print("[警告] S15 是空场景负样本，桌上本来就没有塔，"
                  "门控在这里没有意义 —— 已自动关闭")
        gate.enabled = False
        gate.require_detect = False
    elif sid == "S14":                 # 遮挡场景：被挡掉一块，可见高度天然偏小
        gate.min_ratio = 0.20
        gate.require_detect = True
    elif sid == "S03":                 # 单塔顶只有一半是红/蓝，容易偏小
        gate.min_ratio = 0.30
    return gate


def _compose_preview(bgr: np.ndarray, mm: np.ndarray, state: LiveState, scale: float) -> np.ndarray:
    """左右并排：左=彩色（带准线/十字），右=对齐深度伪彩，底部 HUD。"""
    import cv2

    h, w = bgr.shape[:2]
    left = bgr.copy()

    # 三分线 + 中心十字：对角度时用来判断"塔是否居中/是否正对"
    for k in (1, 2):
        cv2.line(left, (w * k // 3, 0), (w * k // 3, h), (90, 90, 90), 1, cv2.LINE_AA)
        cv2.line(left, (0, h * k // 3), (w, h * k // 3), (90, 90, 90), 1, cv2.LINE_AA)
    cv2.line(left, (w // 2 - 20, h // 2), (w // 2 + 20, h // 2), (0, 255, 0), 1, cv2.LINE_AA)
    cv2.line(left, (w // 2, h // 2 - 20), (w // 2, h // 2 + 20), (0, 255, 0), 1, cv2.LINE_AA)

    # ---- 构图告警：拍的时候就要知道"太近/底角出画"，别等拍完体检才发现 ----
    # 判据和 evaluation/inspect_batch.py 一致（占屏高 >80% 太近、45~70% 合适）
    _draw_framing_guide(left, cv2)

    right = _depth_color_fast(mm)
    right = cv2.resize(right, (w, h), interpolation=cv2.INTER_NEAREST)

    canvas = np.hstack([left, right])
    sz = max(0.35, float(scale))
    canvas = cv2.resize(canvas, (int(canvas.shape[1] * sz), int(canvas.shape[0] * sz)),
                        interpolation=cv2.INTER_AREA)

    # 底部信息条
    bar_h = 52
    bar = np.zeros((bar_h, canvas.shape[1], 3), dtype=np.uint8)
    bar[:] = (28, 28, 28)
    canvas = np.vstack([canvas, bar])

    def put(txt: str, org: tuple, color=(230, 230, 230), s=0.42) -> None:
        cv2.putText(canvas, txt, org, cv2.FONT_HERSHEY_SIMPLEX, s, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(canvas, txt, org, cv2.FONT_HERSHEY_SIMPLEX, s, color, 1, cv2.LINE_AA)

    y0 = canvas.shape[0] - bar_h
    status = "PAUSED" if state.paused else "REC"
    put(f"{status}  {state.session}   已存 {state.captured} 张   下一张 {state.next_name}",
        (10, y0 + 16), (0, 220, 0) if not state.paused else (0, 180, 255))
    put(f"中心 {state.center_mm:5d} mm   中位 {state.median_mm:5d} mm   有效 {state.valid_pct:4.1f}%   "
        f"Δt {state.last_dt_ms:4.1f} ms   帧龄 {state.last_age_ms:4.0f} ms",
        (10, y0 + 34))
    put("q 退出   s 立刻补拍   p 暂停/继续", (10, y0 + 48), (150, 150, 150), 0.38)
    return canvas


class PreviewThread(threading.Thread):
    """取景线程：所有 GUI 调用都在这一个线程里（GTK 要求 GUI 调用同线程）。"""

    def __init__(self, node: Any, state: LiveState, scale: float,
                 dump_path: Optional[Path] = None, fps: float = 30.0) -> None:
        super().__init__(daemon=True, name="r8-preview")
        self.node = node
        self.state = state
        self.scale = scale
        self.dump_path = dump_path
        self.period = 1.0 / max(fps, 1.0)
        self.window = "R8 采集取景  |  q 退出   s 立刻补拍   p 暂停"

    def run(self) -> None:
        import cv2

        while not self.state.stop:
            t0 = time.monotonic()
            with self.node.cv:
                rgb_msg = self.node.latest_rgb
                dep_msg = self.node.latest_depth
            if rgb_msg is None or dep_msg is None:
                time.sleep(0.03)
                continue
            try:
                bgr = decode_color(rgb_msg)
                mm, _ = decode_depth_mm(dep_msg)
            except Exception:  # noqa: BLE001
                time.sleep(0.03)
                continue

            hh, ww = mm.shape[:2]
            self.state.center_mm = int(mm[hh // 2, ww // 2])
            st = depth_stats(mm)
            self.state.median_mm = st["median"]
            self.state.valid_pct = st["valid_ratio"] * 100.0

            canvas = _compose_preview(bgr, mm, self.state, self.scale)

            if self.dump_path is not None:
                try:
                    cv2.imwrite(str(self.dump_path), canvas,
                                [cv2.IMWRITE_JPEG_QUALITY, 80])
                except Exception:  # noqa: BLE001
                    pass

            if self.state.gui_ok:
                try:
                    cv2.imshow(self.window, canvas)
                    key = cv2.waitKey(1) & 0xFF
                except Exception as exc:  # noqa: BLE001
                    print(f"[取景] 窗口不可用（{exc}）；改用 --preview-dump 落文件", flush=True)
                    self.state.gui_ok = False
                    key = 255
                if key in (ord("q"), 27):
                    self.state.stop = True
                elif key == ord("s"):
                    self.state.request_capture = True
                elif key == ord("p"):
                    self.state.paused = not self.state.paused

            dt = time.monotonic() - t0
            time.sleep(max(0.0, self.period - dt))

        if self.state.gui_ok:
            try:
                import cv2

                cv2.destroyAllWindows()
            except Exception:  # noqa: BLE001
                pass


# --------------------------------------------------------------------------- #
# ROS 采集
# --------------------------------------------------------------------------- #
def run_capture(args: argparse.Namespace) -> int:
    gate = build_gate(args)              # 构图门控：不合格的帧不落盘
    try:
        import cv2
    except Exception as exc:  # noqa: BLE001
        print(f"[FATAL] 需要 python3-opencv：{exc}", file=sys.stderr)
        return 4
    try:
        import rclpy
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo, Image
    except Exception as exc:  # noqa: BLE001
        print(f"[FATAL] 导入 ROS 2 失败：{exc}\n"
              "        请先 source /opt/ros/humble/setup.bash，或直接用 ./capture.sh", file=sys.stderr)
        return 5

    # ---------------- 会话目录 ----------------
    stamp_created = datetime.now()
    session = args.session or stamp_created.strftime("%Y%m%d_%H%M%S")
    root = Path(args.out).expanduser().resolve()
    session_dir = root / session
    rgb_dir = session_dir / "rgb"
    depth_dir = session_dir / "depth"
    for d in (rgb_dir, depth_dir):
        d.mkdir(parents=True, exist_ok=True)

    start_index = next_free_index(rgb_dir, args, session)
    if args.start_index is None and start_index > 1:
        print(f"[信息] {rgb_dir} 已有数据，自动从编号 {start_index} 继续（不覆盖旧文件）")

    frames_path = session_dir / "frames.jsonl"
    frames_fp = frames_path.open("a", encoding="utf-8")

    # ---------------- 订阅节点 ----------------
    class Collector(Node):
        def __init__(self) -> None:
            super().__init__("nvwa_r8_capture")
            self.lock = threading.Lock()
            self.cv = threading.Condition(self.lock)
            # 缓冲区要够深：驱动以 15 fps 突发发布、而 Python 消费明显慢于 15 Hz，
            # 浅队列会让 RGB 和深度**各丢各的**，配对成功率暴跌。给到 30 帧约 2 s。
            buf_len = max(12, args.qos_depth * 3)
            self.depth_buf: deque = deque(maxlen=buf_len)   # (stamp, recv, msg)
            self.rgb_buf: deque = deque(maxlen=buf_len)
            self.color_info: Any = None
            self.depth_info: Any = None
            self.n_rgb = 0
            self.n_depth = 0
            self.n_info = 0
            self.last_saved_stamp: float = -1.0   # 已落盘的最后一张 RGB stamp
            self.latest_rgb: Any = None           # 取景线程只读这两条引用
            self.latest_depth: Any = None
            self.color_encoding = ""
            self.depth_encoding = ""
            self.color_size: Tuple[int, int] = (0, 0)
            self.depth_size: Tuple[int, int] = (0, 0)
            self.qos_mode = "reliable" if args.qos in ("auto", "reliable") else "best_effort"
            self._subs: List[Any] = []
            self._grp = ReentrantCallbackGroup()
            self._make_subs(self.qos_mode)
            self._make_info_subs()

        def _make_info_subs(self) -> None:
            """camera_info 与图像分开建：驱动用默认 reliable 发布，拿一次就够。"""
            self._subs.append(self.create_subscription(
                CameraInfo, args.info_topic, self.cb_color_info,
                self._image_qos("reliable", 1), callback_group=self._grp))
            self._subs.append(self.create_subscription(
                CameraInfo, args.depth_info_topic, self.cb_depth_info,
                self._image_qos("reliable", 1), callback_group=self._grp))

        def _make_subs(self, mode: str) -> None:
            """按 QoS 模式重建两路图像订阅（auto 模式会重建一次）。"""
            self.qos_mode = mode
            profile = self._image_qos(mode, args.qos_depth)
            self._subs.append(self.create_subscription(
                Image, args.rgb_topic, self.cb_rgb, profile, callback_group=self._grp))
            self._subs.append(self.create_subscription(
                Image, args.depth_topic, self.cb_depth, profile, callback_group=self._grp))

        def switch_qos(self, mode: str) -> None:
            for sub in self._subs:
                try:
                    self.destroy_subscription(sub)
                except Exception:  # noqa: BLE001
                    pass
            self._subs.clear()
            self._make_subs(mode)
            self._make_info_subs()

        @staticmethod
        def _image_qos(mode: str, depth: int) -> Any:
            rel = (ReliabilityPolicy.RELIABLE if mode == "reliable"
                   else ReliabilityPolicy.BEST_EFFORT)
            return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                              reliability=rel, durability=DurabilityPolicy.VOLATILE)

        @staticmethod
        def _t(msg: Any, recv: float) -> float:
            s = msg.header.stamp
            return s.sec + s.nanosec * 1e-9 if (s.sec or s.nanosec) else recv

        def cb_rgb(self, msg: Any) -> None:
            recv = time.time()
            with self.cv:
                self.n_rgb += 1
                self.color_encoding = str(msg.encoding)
                self.color_size = (int(msg.width), int(msg.height))
                self.latest_rgb = msg
                self.rgb_buf.append((self._t(msg, recv), recv, msg))
                self.cv.notify_all()

        def cb_depth(self, msg: Any) -> None:
            recv = time.time()
            with self.cv:
                self.n_depth += 1
                self.depth_encoding = str(msg.encoding)
                self.depth_size = (int(msg.width), int(msg.height))
                self.latest_depth = msg
                self.depth_buf.append((self._t(msg, recv), recv, msg))
                self.cv.notify_all()

        def cb_color_info(self, msg: Any) -> None:
            with self.cv:
                if self.color_info is None:
                    self.color_info = msg
                    self.n_info += 1
                    self.cv.notify_all()

        def cb_depth_info(self, msg: Any) -> None:
            with self.cv:
                if self.depth_info is None:
                    self.depth_info = msg
                    self.cv.notify_all()

        def wait_pair(self, not_before: float, deadline: float):
            """挑一对 RGB/Depth 返回 (rgb_t, rgb_msg, dep_t, dep_msg, dt, age)。

            选帧规则（三条同时满足）：
              1. 接收时刻 >= not_before —— 即"本次节拍之后才算新帧"，
                 not_before 用**接收时刻**而非 stamp：驱动若给 0 时间戳或与系统
                 时钟不同源，用 stamp 比较会永远等不到新帧；
              2. stamp 严格大于上一张已保存的 RGB stamp —— 绝不把同一帧存两遍；
              3. 与该 RGB 的 |Δt| 最小的深度帧，且 |Δt| <= --max-sync-dt。

            抖动处理：相机偶尔会漏帧（实测 15 fps 档位会抖到 ~6-9 Hz），
            所以调用方把 not_before 设成"节拍时刻 - max_age"，允许复用刚收到的
            帧；只要超过 --max-age 就继续等新帧，绝不拿过期帧充数。
            超差 / 等不到返回 None，由调用方记 skipped —— 宁缺毋滥。
            """
            with self.cv:
                while True:
                    # 从新到旧找：取"最新且够新"的一帧，而不是最旧的那帧。
                    # 反过来找会让帧龄恒定等于 max_age（实测 280 ms 的死滞后）。
                    rgb = None
                    for (t, r, m) in reversed(self.rgb_buf):
                        if r >= not_before and t > self.last_saved_stamp:
                            rgb = (t, r, m)
                            break
                    if rgb is not None:
                        rgb_t, rgb_recv, rgb_msg = rgb
                        best = None
                        for (dt_, drecv, dmsg) in self.depth_buf:
                            delta = abs(dt_ - rgb_t)
                            if best is None or delta < best[0]:
                                best = (delta, dt_, dmsg)
                        if best is not None and best[0] <= args.max_sync_dt:
                            while self.rgb_buf and self.rgb_buf[0][1] <= rgb_recv:
                                self.rgb_buf.popleft()
                            return rgb_t, rgb_msg, best[1], best[2], best[0], time.time() - rgb_recv
                    remain = deadline - time.monotonic()
                    if remain <= 0:
                        return None
                    self.cv.wait(min(remain, 0.05))

    rclpy.init()
    node = Collector()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    bag_proc: Optional[subprocess.Popen] = None
    if args.bag:
        bag_dir = session_dir / "bag"
        if bag_dir.exists():
            print(f"[警告] {bag_dir} 已存在，跳过本次 bag 录制")
        else:
            topics = [args.rgb_topic, args.depth_topic, args.info_topic, args.depth_info_topic]
            try:
                bag_proc = subprocess.Popen(["ros2", "bag", "record", "-o", str(bag_dir), *topics],
                                            stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
                print(f"[信息] ros2 bag 录制中 -> {bag_dir} (pid={bag_proc.pid})")
            except FileNotFoundError:
                print("[警告] 找不到 ros2 命令，跳过 bag 录制")

    stop = {"flag": False}

    def on_signal(_sig: int, _frm: Any) -> None:
        stop["flag"] = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    print(f"[信息] 输出会话：{session_dir}")
    print(f"[信息] 订阅：{args.rgb_topic} + {args.depth_topic}"
          f"（QoS {args.qos} -> {node.qos_mode}，最大同步误差 {args.max_sync_dt * 1000:.0f} ms）")
    _ref = build_reference(args)
    print(f"[信息] 参考系：{_ref['ref_frame']}"
          + (f"，机位偏航 {_ref['yaw_deg']:+.0f}°" if _ref["yaw_deg"] is not None else "")
          + (f"，相机高 {_ref['height_m']:.2f} m" if _ref["height_m"] is not None else "")
          + (f"，距塔 {_ref['standoff_m']:.2f} m" if _ref["standoff_m"] is not None else "")
          + ("（混色塔顶方向可输出）" if _ref["ref_frame"] != "UNKNOWN"
             else "（方向类字段将输出 UNKNOWN）"))
    if gate.enabled:
        print(f"[信息] 构图门控：开（占屏高 {gate.min_ratio:.0%}~{gate.max_ratio:.0%}、"
              f"四边不裁、要能看到方块）—— 不合格的帧**不会落盘**，"
              f"画面左上角显示 OK..SAVING 时才会存")
    else:
        print("[信息] 构图门控：关 —— 所有帧都存，拍完得自己挑")
    print(f"[信息] 节拍：{args.interval:.3f} s/帧 ≈ {1.0 / max(args.interval, 1e-6):.2f} Hz，"
          f"{'不限张数，Ctrl-C 结束' if args.count <= 0 else f'共 {args.count} 张'}")
    print(f"[信息] 文件名格式：{args.name_format}  起始编号 {start_index}"
          + (f"  前缀 '{args.prefix}'" if args.prefix else ""))

    # ---------------- 等首帧（auto 模式下自动换 QoS）----------------
    t_wait0 = time.monotonic()
    tried_fallback = False
    while time.monotonic() - t_wait0 < args.wait_frame:
        with node.cv:
            got_rgb = node.n_rgb > 0
            got_dep = node.n_depth > 0
        # same-name 发布端若用 best_effort，reliable 订阅永远匹配不上：
        # 等 4 秒还是零帧就退回 best_effort 再等（会明显丢帧，但至少能采）。
        if (not tried_fallback and args.qos == "auto" and not got_rgb
                and time.monotonic() - t_wait0 > 4.0):
            tried_fallback = True
            print("[提示] reliable 订阅 4s 无数据，自动退回 best_effort（可能丢帧）")
            node.switch_qos("best_effort")
            t_wait0 = time.monotonic()
        if got_rgb and got_dep:
            break
        time.sleep(0.1)
    else:
        with node.cv:
            n_rgb, n_dep = node.n_rgb, node.n_depth
        print(f"[FATAL] {args.wait_frame:.0f}s 内没同时拿到 RGB 和深度"
              f"（rgb={n_rgb}, depth={n_dep}）", file=sys.stderr)
        diagnose_no_frames(args)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        frames_fp.close()
        return 3

    if args.warmup > 0:
        time.sleep(args.warmup)

    # ---------------- 主循环 ----------------
    manifest: Dict[str, Any] = {
        "schema": SCHEMA,
        "session": session,
        "created_at": stamp_created.isoformat(timespec="seconds"),
        "host": socket.gethostname(),
        "user": os.environ.get("USER", ""),
        "python": platform.python_version(),
        "argv": sys.argv,
        "out_dir": str(session_dir),
        "label": args.label,
        "topics": {
            "rgb": args.rgb_topic, "depth": args.depth_topic,
            "color_info": args.info_topic, "depth_info": args.depth_info_topic,
        },
        "qos": {"requested": args.qos, "actual": node.qos_mode, "depth": args.qos_depth},
        "timing": {"interval_s": args.interval, "target_hz": round(1.0 / max(args.interval, 1e-6), 3),
                   "max_sync_dt_ms": args.max_sync_dt * 1000.0, "warmup_s": args.warmup},
        "naming": {"format": args.name_format, "prefix": args.prefix, "start_index": start_index},
        "tower_profile": ({"name": args.profile, "expected": args.profile_expected}
                          if args.profile else None),
        "capture_scenario": args.scenario_info,
        "camera_reference": build_reference(args),
        "quality_gate": gate.as_dict(),
        "files": {"rgb_dir": "rgb", "depth_dir": "depth", "frames": "frames.jsonl",
                  "camera_info": "camera_info.yaml"},
    }

    # 会话 README：给标注同学和后续脚本看怎么读深度
    (session_dir / "README.md").write_text(
        f"# {session}\n\n"
        f"由 `r8/capture/capture_rgbd.py` 采集（schema {SCHEMA}）。\n\n"
        "| 文件 | 内容 |\n| --- | --- |\n"
        "| `rgb/*.png` | 8 bit 彩色，BGR 存储（cv2 直接可读） |\n"
        "| `depth/*.png` | **16 bit 毫米**深度，已对齐到彩色，0 = 无回波 |\n"
        "| `camera_info.yaml` | 彩色与对齐深度的内参/畸变；两者同系同内参 |\n"
        "| `frames.jsonl` | 每帧时间戳、RGB↔深度同步误差、深度有效比例/量程 |\n"
        "| `manifest.json` | 会话元数据 |\n\n"
        "读法：\n\n```python\n"
        "import cv2, numpy as np\n"
        "color = cv2.imread('rgb/00001.png')            # HxWx3 uint8 BGR\n"
        "depth = cv2.imread('depth/00001.png', -1)      # HxW uint16 毫米\n"
        "```\n\n"
        "不要用图像查看器另存深度图，也不要拿伪彩图测距。\n",
        encoding="utf-8")

    captured = skipped = rejected = 0
    gate_skipped = 0
    gate_msg_at = 0.0
    dts: List[float] = []
    first_stamp: Optional[float] = None
    last_stamp: Optional[float] = None
    t_start = time.monotonic()
    out_files: List[str] = []
    info_written = False
    index = start_index
    tick = 0
    t0 = time.monotonic()

    # ---------------- 实时取景 ----------------
    # 默认 auto：有图形界面就开。取景线程独立于采集节拍跑 ~30 Hz —— 0.2 s 才动一下
    # 的画面根本没法用来对角度。
    want_preview = (bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
                    if args.preview is None else bool(args.preview))
    state = LiveState()
    state.session = session
    preview_thread: Optional[PreviewThread] = None
    if want_preview or args.preview_dump:
        dump = Path(args.preview_dump).expanduser().resolve() if args.preview_dump else None
        if dump is not None:
            dump.parent.mkdir(parents=True, exist_ok=True)
        state.gui_ok = want_preview
        preview_thread = PreviewThread(node, state, args.preview_scale, dump, args.preview_hz)
        preview_thread.start()
        print(f"[信息] 取景：{'窗口已开' if want_preview else '仅落文件'}"
              + (f"，同时写 {dump}" if dump else "")
              + "  （q 退出 / s 立刻补拍 / p 暂停）")
    else:
        print("[信息] 取景关闭（无图形界面或 --no-preview）；可加 --preview-dump <路径> 落文件")

    try:
        while not stop["flag"] and not state.stop:
            if args.count > 0 and captured >= args.count:
                break
            if state.paused:                      # 按了 p：只取景，不落盘
                time.sleep(0.05)
                continue
            # 预热已经单独 sleep 过了，这里不要再加 warmup，否则整轮会白白晚 warmup 秒
            target = t0 + tick * args.interval
            now = time.monotonic()
            if state.request_capture:             # 按了 s：不等节拍，立刻拍
                state.request_capture = False
                tick = max(tick, int((now - t0) / max(args.interval, 1e-6)))
            elif target > now:
                time.sleep(min(target - now, 0.05))
                continue
            tick += 1

            deadline = time.monotonic() + max(1.0, 3.0 * args.interval)
            t_wait = time.perf_counter()
            pair = node.wait_pair(not_before=time.time() - args.max_age, deadline=deadline)
            t_wait = time.perf_counter() - t_wait
            if pair is None:
                skipped += 1
                print(f"[跳过] 第 {skipped} 次节拍：{args.max_age * 1000:.0f}ms 内没有可用的"
                      f"同步 RGB/Depth 对（相机断流或 |Δt| > {args.max_sync_dt * 1000:.0f}ms）")
                continue
            rgb_t, rgb_msg, dep_t, dep_msg, dt, age = pair
            if abs(dt) > args.max_sync_dt:  # 双保险
                rejected += 1
                continue
            node.last_saved_stamp = rgb_t

            name = build_name(args.name_format, args, session, index, rgb_t)
            rgb_path = rgb_dir / (name + (".jpg" if args.color_format == "jpg" else ".png"))
            dep_path = depth_dir / (name + ".png")

            t_dec = time.perf_counter()
            try:
                bgr = decode_color(rgb_msg)
                mm, dep_src = decode_depth_mm(dep_msg)
            except ValueError as exc:
                rejected += 1
                print(f"[拒绝] {name}: {exc}")
                continue
            t_dec = time.perf_counter() - t_dec

            # ---- 落盘门控：构图不合格的帧不存 ----
            # 拍完再挑帧只能救回一部分，而且人要逐张过；这里直接不放行。
            if gate.enabled:
                ok, why, ratio = frame_gate(bgr, gate)
                if not ok:
                    gate_skipped += 1
                    gate.note_reject(why)
                    now_g = time.monotonic()
                    if now_g - gate_msg_at >= 1.0:     # 最多每秒提示一次，别刷屏
                        gate_msg_at = now_g
                        print(f"[门控] 不存这张：{why}（已跳过 {gate_skipped} 帧；"
                              f"调好距离/高度后会自动开始存）")
                    continue

            t_save = time.perf_counter()
            cparams = [cv2.IMWRITE_PNG_COMPRESSION, int(args.png_level)]
            try:
                if args.color_format == "jpg":
                    cv2.imwrite(str(rgb_path), bgr, [cv2.IMWRITE_JPEG_QUALITY, int(args.jpeg_quality)])
                else:
                    cv2.imwrite(str(rgb_path), bgr, cparams)
                cv2.imwrite(str(dep_path), mm, cparams)
                if args.depth_preview:
                    cv2.imwrite(str(depth_dir / (name + "_vis.png")), _depth_vis(mm), cparams)
            except OSError as exc:
                rejected += 1
                print(f"[拒绝] {name}: 落盘失败 {exc}")
                continue
            t_save = time.perf_counter() - t_save

            if not info_written:
                _write_camera_info(session_dir / "camera_info.yaml", node.color_info, node.depth_info)
                info_written = True

            rec = {
                "name": name,
                "index": index,
                "rgb": str(rgb_path.relative_to(session_dir)),
                "depth": str(dep_path.relative_to(session_dir)),
                "rgb_stamp": round(rgb_t, 6),
                "depth_stamp": round(dep_t, 6),
                "sync_dt_ms": round(dt * 1000.0, 3),
                "rgb_encoding": str(rgb_msg.encoding),
                "depth_encoding": str(dep_msg.encoding),
                "depth_saved_encoding": dep_src,
                "size": [int(mm.shape[1]), int(mm.shape[0])],
                "depth_stats": depth_stats(mm),
                "wall_time": datetime.now().isoformat(timespec="milliseconds"),
                "elapsed_s": round(time.monotonic() - t_start, 3),
                "frame_age_ms": round(age * 1000.0, 1),
            }
            frames_fp.write(json.dumps(rec, ensure_ascii=False) + "\n")
            frames_fp.flush()

            captured += 1
            dts.append(abs(dt))
            first_stamp = rgb_t if first_stamp is None else first_stamp
            last_stamp = rgb_t
            out_files.append(name)
            st = rec["depth_stats"]
            timing = (f"  [耗时 等{t_wait * 1000:.0f} 解{t_dec * 1000:.0f}"
                      f" 存{t_save * 1000:.0f}ms]" if args.debug_timing else "")
            print(f"[{captured:>4}{'/' + str(args.count) if args.count > 0 else ''}] {name}"
                  f"  Δt={dt * 1000:5.1f}ms  帧龄={age * 1000:4.0f}ms"
                  f"  深度有效 {st['valid_ratio'] * 100:5.1f}%"
                  f"  {st['min']}~{st['max']}mm  中位 {st['median']}mm{timing}")
            index += 1

            # 取景线程读这些状态；它自己按 30 Hz 刷新，不受这里的节拍影响
            state.captured = captured
            state.index = index
            state.next_name = name
            state.last_dt_ms = dt * 1000.0
            state.last_age_ms = age * 1000.0

    except KeyboardInterrupt:
        stop["flag"] = True
        state.stop = True
    finally:
        duration = time.monotonic() - t_start
        manifest.update({
            "finished_at": datetime.now().isoformat(timespec="seconds"),
            "camera": {
                "color_encoding": node.color_encoding,
                "color_size": list(node.color_size),
                "depth_encoding": node.depth_encoding,
                "depth_size": list(node.depth_size),
                "depth_unit": "mm",
                "depth_aligned_to_color": True,
            },
            "quality_gate": gate.as_dict(),            # 这里再取一次：拒绝原因在循环里才产生
            "counts": {"captured": captured,           # **本次运行**存了几张
                       "total_in_session": _count_rgb_files(rgb_dir),   # 目录里累计多少张
                       "skipped": skipped, "rejected": rejected,
                       "gate_skipped": gate_skipped,
                       "next_index": index, "received_rgb": node.n_rgb,
                       "received_depth": node.n_depth, "received_color_info": node.n_info},
            "stats": {
                "duration_s": round(duration, 2),
                "effective_hz": round(captured / duration, 3) if duration > 0 else 0.0,
                "sync_dt_ms_mean": round(float(np.mean(dts)) * 1000.0, 3) if dts else None,
                "sync_dt_ms_max": round(float(np.max(dts)) * 1000.0, 3) if dts else None,
                "first_stamp": first_stamp, "last_stamp": last_stamp,
            },
            "frames": out_files,
            "bag": str(session_dir / "bag") if args.bag else None,
        })
        (session_dir / "manifest.json").write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
        frames_fp.close()

        state.stop = True
        if preview_thread is not None:
            preview_thread.join(timeout=2.0)
        if bag_proc is not None:
            bag_proc.send_signal(signal.SIGINT)
            try:
                bag_proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                bag_proc.kill()
            print(f"[信息] bag 已保存：{session_dir / 'bag'}")
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

        if duration > 0:
            print(f"\n[完成] 采集 {captured} 帧，跳过 {skipped}，拒绝 {rejected}，"
                  f"门控拦下 {gate_skipped}，"
                  f"用时 {duration:.1f}s（有效 {captured / duration:.2f} Hz）")
        else:
            print(f"\n[完成] 采集 {captured} 帧")
        if dts:
            print(f"[完成] RGB↔深度同步误差：平均 {np.mean(dts) * 1000:.1f} ms，"
                  f"最大 {np.max(dts) * 1000:.1f} ms")
        print(f"[完成] 目录：{session_dir}")
        print(f"[完成] 下一张编号：{index}（继续采集不会覆盖已有文件）")
    return 0


def diagnose_no_frames(args: argparse.Namespace) -> None:
    """收不到帧时自动查一遍，给出**结论**而不是一份检查清单。

    这两类原因从采集端完全看不出区别，但处理方式完全不同：
      A. 驱动节点死了（launch 还活着，话题列表是残影）→ 重启驱动
      B. 两个驱动抢设备（SDK 拿 nil capture）→ 杀掉多余的
      C. 相机没插好 / 没插 USB3 → 插回去
    """
    import re
    import shutil
    import subprocess

    def run(cmd: List[str]) -> str:
        try:
            return subprocess.run(cmd, capture_output=True, text=True, timeout=6).stdout
        except Exception:  # noqa: BLE001
            return ""

    print("\n[自动诊断]", file=sys.stderr)

    # 1) 硬件在不在
    usb = run(["lsusb"]) if shutil.which("lsusb") else ""
    has_usb = "045e:097" in usb
    print(f"  相机 USB   ：{'找到 045e:097x' if has_usb else '✗ 没找到（没插 / 线 / 供电）'}",
          file=sys.stderr)

    # 2) 驱动节点活着吗（launch 活着不等于节点活着）
    def real_node_lines(out: str) -> List[str]:
        """只认"命令行以可执行文件绝对路径开头"的进程。

        不加这条会被自己的 shell 包装骗到：`bash -c '... azure_kinect_ros_driver/node ...'`
        的命令行里也含这个字符串，pgrep -f 会算成第二个驱动，于是误报"两个在抢设备"。
        """
        keep = []
        for ln in out.splitlines():
            parts = ln.strip().split(None, 1)
            if len(parts) != 2:
                continue
            pid, cmd = parts
            if not cmd.startswith("/") or not cmd.split()[0].endswith("/node"):
                continue
            if pid in (str(os.getpid()), str(os.getppid())):
                continue
            keep.append(ln)
        return keep

    nodes = real_node_lines(run(
        ["pgrep", "-af", "azure_kinect_ros_driver/lib/azure_kinect_ros_driver/node"]))
    launches = real_node_lines(run(["pgrep", "-af", "ros2 launch azure_kinect_ros_driver"]))
    n_node = len(nodes)
    n_launch = len(launches)
    if n_node == 0 and n_launch:
        print(f"  驱动节点   ：✗ 已死（launch 进程还有 {n_launch} 个，但 node 没了）",
              file=sys.stderr)
    elif n_node > 1:
        print(f"  驱动节点   ：✗ 有 {n_node} 个在抢设备（SDK 会拿到 nil capture）",
              file=sys.stderr)
    elif n_node == 1:
        print("  驱动节点   ：在跑", file=sys.stderr)
    else:
        print("  驱动节点   ：✗ 没在跑", file=sys.stderr)

    # 3) 话题有没有**发布者**
    #    注意：`ros2 topic list` 里出现不代表有人在发 —— 只有订阅者（本程序自己）
    #    的话题也会被列出来。必须看 topic info 的 Publisher count。
    def publishers(topic: str) -> int:
        out = run(["ros2", "topic", "info", topic])
        m = re.search(r"Publisher count:\s*(\d+)", out)
        return int(m.group(1)) if m else -1

    pub_rgb, pub_dep = publishers(args.rgb_topic), publishers(args.depth_topic)
    if pub_rgb > 0 and pub_dep > 0:
        print(f"  话题       ：两个都有发布者（{pub_rgb}/{pub_dep}）", file=sys.stderr)
    else:
        bad = [t for t, n in ((args.rgb_topic, pub_rgb), (args.depth_topic, pub_dep)) if n <= 0]
        print(f"  话题       ：✗ 没有发布者：{', '.join(bad)}"
              f"（列表里有也只是订阅端残影）", file=sys.stderr)

    # 4) 结论 + 一条能直接执行的命令
    print("\n  结论与处理：", file=sys.stderr)
    if not has_usb:
        print("    相机没被识别。插好 USB（必须 USB3 口，直连别用 USB2 hub），再跑：\n"
              "      ./kinect_up.sh --check", file=sys.stderr)
    elif n_node == 0:
        print("    驱动节点不在了（node 崩溃或被杀）。重启驱动：\n"
              "      pkill -f azure_kinect_ros_driver; sleep 2; ./kinect_up.sh", file=sys.stderr)
    elif n_node > 1:
        print("    多个驱动在抢设备。全部杀掉后只起一个：\n"
              "      pkill -f azure_kinect_ros_driver; sleep 2; ./kinect_up.sh", file=sys.stderr)
    elif pub_rgb <= 0 or pub_dep <= 0:
        print("    驱动进程在，但没有图像发布者 —— 节点多半已经崩了但 launch 还挂着。重启：\n"
              "      pkill -f azure_kinect_ros_driver; sleep 2; ./kinect_up.sh", file=sys.stderr)
    else:
        print("    话题在发但这边收不到，检查 QoS 和话题名：\n"
              f"      当前 {args.rgb_topic} / {args.depth_topic}，--qos auto|reliable|best_effort\n"
              "      ros2 topic hz " + args.rgb_topic, file=sys.stderr)


def _count_rgb_files(rgb_dir: Path) -> int:
    """目录里实际有多少张彩色图。

    为什么 manifest 需要这个字段：同一个 session 再跑一轮会**自动接着编号**，
    但 manifest 每次都被重写，`captured` 只记本轮。实测过一个目录 240 张、
    manifest 写 120 —— 谁按 manifest 算数据量都会少报一半。
    """
    n = 0
    try:
        for pat in ("*.png", "*.jpg", "*.jpeg"):
            n += sum(1 for _ in rgb_dir.glob(pat))
    except OSError:
        return n
    return n


def _depth_vis(mm: np.ndarray) -> np.ndarray:
    """伪彩预览图。**仅供人眼检查**，任何测距都必须读原始 16bit PNG。"""
    import cv2

    valid = mm[mm > 0]
    hi = float(np.percentile(valid, 99)) if valid.size else 1.0
    norm = np.clip(mm.astype(np.float32) / max(hi, 1.0) * 255.0, 0, 255).astype(np.uint8)
    norm[mm == 0] = 0
    return cv2.applyColorMap(norm, cv2.COLORMAP_JET)


def _write_camera_info(path: Path, color_info: Any, depth_info: Any) -> None:
    payload = {
        "note": "depth_to_rgb 已对齐到彩色：两者同坐标系、同内参，像素可直接反投影",
        "color": camera_info_dict(color_info),
        "depth_to_rgb": camera_info_dict(depth_info),
        "written_at": datetime.now().isoformat(timespec="seconds"),
    }
    try:
        import yaml

        path.write_text(yaml.safe_dump(payload, allow_unicode=True, sort_keys=False), encoding="utf-8")
    except Exception:  # noqa: BLE001
        path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    args.profile_expected = None
    args.scenario_info = None
    if args.list_scenarios:
        print_scenarios(load_scenarios())
        return 0
    if args.list_profiles:
        print_profiles(load_profiles())
        return 0
    if args.scenario and args.profile:
        raise SystemExit("--scenario 与 --profile 二选一：日常采集用 --scenario（15 组），"
                         "--profile 用于精确指定 30 类中的某一类")
    if args.scenario:
        apply_scenario(args, load_scenarios())

    if args.profile:
        apply_profile(args, load_profiles())
        print("[提示] --profile 是按塔结构(30 类)命名；日常采集用 --scenario 更省事")
    if args.interval <= 0:
        raise SystemExit("--interval 必须 > 0")
    if args.dry_run:
        session = args.session or datetime.now().strftime("%Y%m%d_%H%M%S")
        start = args.start_index if args.start_index is not None else 1
        print(f"输出根目录：{Path(args.out).expanduser().resolve()}")
        print(f"会话目录  ：{session}/{{rgb,depth}}")
        print(f"模板      ：{args.name_format}")
        sample_stamp = time.time()      # 用当前时间做样例，{stamp_s}/{clock} 才像真的
        for i in range(start, start + 5):
            n = build_name(args.name_format, args, session, i, sample_stamp)
            print(f"  第 {i:>5} 张 -> rgb/{n}.png  +  depth/{n}.png")
        print("（--dry-run 只检查命名，不连相机）")
        return 0
    return run_capture(args)


if __name__ == "__main__":
    sys.exit(main())
