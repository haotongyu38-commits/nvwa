#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""校验一次 RGB-D 采集是否可用来做数据集（R8）

它回答的问题不是"文件在不在"，而是"这份数据能不能直接进训练/几何流程"：

  * 每帧 rgb/depth 是否成对存在、尺寸是否与 camera_info 一致
  * depth 是否真是 16 bit 毫米（不是 8 bit 伪彩、不是浮点米）
  * frames.jsonl 里记的深度统计与 PNG 实测值是否一致（防止写盘截断/缩放漂移）
  * RGB 与深度的同步误差分布、帧龄分布
  * 命名是否连续、有无重复、有无空文件
  * 可选 --bag：拿 rosbag 里的原始消息逐帧比对深度数组是否**完全相等**

用法
----
    python3 r8/capture/verify_session.py r8/raw/sessions/RR_aligned_001
    python3 r8/capture/verify_session.py r8/raw/sessions/RR_aligned_001 --bag <session>/bag

退出码：0 全部通过；1 有警告；2 有错误。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np


def load_frames(session: Path) -> List[Dict[str, Any]]:
    path = session / "frames.jsonl"
    if not path.is_file():
        raise SystemExit(f"[错误] 缺少 {path}")
    out = []
    with path.open(encoding="utf-8") as fp:
        for line in fp:
            line = line.strip()
            if line:
                out.append(json.loads(line))
    return out


def read_depth_png(path: Path) -> np.ndarray:
    import cv2

    img = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if img is None:
        raise ValueError(f"读不出来：{path}")
    return img


def check_session(session: Path) -> Tuple[List[str], List[str], Dict[str, Any]]:
    errors: List[str] = []
    warnings: List[str] = []
    info: Dict[str, Any] = {}

    manifest_path = session / "manifest.json"
    manifest: Dict[str, Any] = {}
    if manifest_path.is_file():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    else:
        warnings.append("缺少 manifest.json（采集被打断？）")

    info_path = session / "camera_info.yaml"
    cam: Dict[str, Any] = {}
    if info_path.is_file():
        try:
            import yaml

            cam = yaml.safe_load(info_path.read_text(encoding="utf-8")) or {}
        except Exception:  # noqa: BLE001
            cam = json.loads(info_path.read_text(encoding="utf-8"))
        if not cam.get("color"):
            warnings.append("camera_info.yaml 里没有 color 内参")
    else:
        errors.append("缺少 camera_info.yaml —— 无法把像素反投影成 3D 点")

    frames = load_frames(session)
    if not frames:
        errors.append("frames.jsonl 是空的")
        return errors, warnings, info

    color_hw: Optional[Tuple[int, int]] = None
    if cam.get("color"):
        color_hw = (int(cam["color"]["height"]), int(cam["color"]["width"]))

    dts: List[float] = []
    ages: List[float] = []
    valid_ratios: List[float] = []
    names: List[str] = []
    depth_dtypes = set()

    for rec in frames:
        name = rec.get("name", "?")
        names.append(name)
        rgb_p = session / rec["rgb"]
        dep_p = session / rec["depth"]
        if not rgb_p.is_file():
            errors.append(f"{name}: 缺彩色文件 {rec['rgb']}")
            continue
        if not dep_p.is_file():
            errors.append(f"{name}: 缺深度文件 {rec['depth']}")
            continue
        if rgb_p.stat().st_size == 0 or dep_p.stat().st_size == 0:
            errors.append(f"{name}: 有空文件")
            continue

        mm = read_depth_png(dep_p)
        depth_dtypes.add(str(mm.dtype))
        if mm.dtype != np.uint16:
            errors.append(f"{name}: 深度不是 uint16 而是 {mm.dtype} —— 不是无损毫米图")
            continue
        if mm.ndim != 2:
            errors.append(f"{name}: 深度不是单通道（shape={mm.shape}）—— 像是伪彩图")
            continue
        if color_hw and mm.shape != color_hw:
            errors.append(f"{name}: 深度尺寸 {mm.shape} 与 camera_info {color_hw} 不一致")

        # 与 frames.jsonl 记录的统计比对：写盘被缩放/截断会在这里暴露
        rec_stats = rec.get("depth_stats") or {}
        if rec_stats:
            valid = mm[mm > 0]
            got_ratio = float(valid.size) / mm.size
            if abs(got_ratio - rec_stats.get("valid_ratio", 0)) > 0.02:
                errors.append(f"{name}: 深度有效比例实测 {got_ratio:.3f} 与记录"
                              f" {rec_stats.get('valid_ratio')} 不符")
            if valid.size and int(valid.max()) != int(rec_stats.get("max", -1)):
                errors.append(f"{name}: 深度最大值实测 {int(valid.max())} 与记录"
                              f" {rec_stats.get('max')} 不符（数值被改写？）")

        dts.append(abs(float(rec.get("sync_dt_ms", 0.0))))
        if "frame_age_ms" in rec:
            ages.append(float(rec["frame_age_ms"]))
        if rec.get("depth_stats"):
            valid_ratios.append(float(rec["depth_stats"]["valid_ratio"]))

    if len(set(names)) != len(names):
        errors.append("存在重名帧")
    dups = [n for n in set(names) if names.count(n) > 1]
    if dups:
        errors.append(f"重复命名：{sorted(dups)[:5]}")

    info.update({
        "frames": len(frames),
        "depth_dtypes": sorted(depth_dtypes),
        "sync_dt_ms_mean": round(float(np.mean(dts)), 3) if dts else None,
        "sync_dt_ms_max": round(float(np.max(dts)), 3) if dts else None,
        "frame_age_ms_mean": round(float(np.mean(ages)), 1) if ages else None,
        "depth_valid_ratio_mean": round(float(np.mean(valid_ratios)), 3) if valid_ratios else None,
        "color_hw": color_hw,
    })

    if dts and float(np.max(dts)) > 30.0:
        warnings.append(f"有帧的 RGB↔深度误差超过 30 ms（最大 {np.max(dts):.1f} ms）")
    if valid_ratios and float(np.mean(valid_ratios)) < 0.15:
        warnings.append(f"深度有效像素只有 {np.mean(valid_ratios) * 100:.1f}%，"
                        "检查是否对着玻璃/黑绒/超量程物体")
    if len(frames) < 20:
        warnings.append(f"只有 {len(frames)} 帧，样本量偏少")

    # 编号连续性（同一前缀 + 5 位数字）
    idxs = []
    for rec in frames:
        v = rec.get("index")
        if isinstance(v, int):
            idxs.append(v)
    if idxs and sorted(idxs) != list(range(min(idxs), min(idxs) + len(idxs))):
        warnings.append("编号不连续（可能是分批续拍，正常但请确认没漏拍）")

    return errors, warnings, info


def compare_with_bag(session: Path, bag_dir: Path, limit: int = 5) -> List[str]:
    """拿 bag 里的原始深度消息跟落盘 PNG 逐像素比对（完全相等才算通过）。"""
    msgs: List[str] = []
    try:
        import rclpy.serialization
        import rosbag2_py
        from sensor_msgs.msg import Image
    except Exception as exc:  # noqa: BLE001
        return [f"跳过 bag 比对：{exc}（需要 source ROS 2）"]

    if not bag_dir.is_dir():
        return [f"跳过 bag 比对：{bag_dir} 不存在"]

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr",
                                    output_serialization_format="cdr"))
    # 按 stamp 建索引（只留深度）
    table: Dict[Tuple[int, int], Any] = {}
    while reader.has_next():
        topic, data, _t = reader.read_next()
        if not topic.endswith("depth_to_rgb/image_raw"):
            continue
        msg = rclpy.serialization.deserialize_message(data, Image)
        table[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = msg

    frames = load_frames(session)[:limit]
    for rec in frames:
        sec, nsec = int(rec["depth_stamp"]), int(round((rec["depth_stamp"] % 1) * 1e9))
        key = (sec, nsec)
        msg = table.get(key)
        if msg is None:
            # stamp 取整误差兜底：找 ±1ms 内最接近的
            best = None
            for (s2, n2), m2 in table.items():
                d = abs((s2 + n2 * 1e-9) - float(rec["depth_stamp"]))
                if d < 1e-3 and (best is None or d < best[0]):
                    best = (d, m2)
            msg = best[1] if best else None
        if msg is None:
            msgs.append(f"{rec['name']}: bag 里找不到对应深度帧")
            continue
        h, w, step = msg.height, msg.width, msg.step
        raw = np.frombuffer(memoryview(msg.data), dtype=np.uint16)[: (step // 2) * h]
        bag_mm = raw.reshape(h, step // 2)[:, :w]
        png_mm = read_depth_png(session / rec["depth"])
        if bag_mm.shape != png_mm.shape:
            msgs.append(f"{rec['name']}: 形状不一致 bag{bag_mm.shape} vs png{png_mm.shape}")
        elif not np.array_equal(bag_mm, png_mm):
            diff = int(np.abs(bag_mm.astype(np.int64) - png_mm.astype(np.int64)).max())
            msgs.append(f"{rec['name']}: 深度与 bag 不一致，最大差 {diff} mm")
        else:
            msgs.append(f"{rec['name']}: OK（与 bag 逐像素一致，{png_mm.shape[1]}x{png_mm.shape[0]}）")
    return msgs


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="校验 R8 采集会话数据")
    ap.add_argument("session", help="会话目录，如 r8/raw/sessions/RR_aligned_001")
    ap.add_argument("--bag", default=None, help="同时比对 rosbag（可给出会话下的 bag 目录）")
    args = ap.parse_args(argv)

    session = Path(args.session).expanduser().resolve()
    if not session.is_dir():
        print(f"[错误] {session} 不是目录", file=sys.stderr)
        return 2

    errors, warnings, info = check_session(session)
    print(f"会话：{session}")
    for k, v in info.items():
        print(f"  {k:24s} {v}")

    if args.bag:
        print("\n[bag 逐像素比对]")
        for line in compare_with_bag(session, Path(args.bag).expanduser().resolve()):
            print("  " + line)

    if warnings:
        print("\n[警告]")
        for w in warnings:
            print("  - " + w)
    if errors:
        print("\n[错误]")
        for e in errors[:40]:
            print("  - " + e)
        if len(errors) > 40:
            print(f"  ... 还有 {len(errors) - 40} 条")
        return 2
    print("\n[通过] 没有发现阻塞性问题" if not warnings else "\n[通过] 有警告，无错误")
    return 1 if warnings else 0


if __name__ == "__main__":
    sys.exit(main())
