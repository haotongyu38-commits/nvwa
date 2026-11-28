#!/usr/bin/env python3
"""Read-only B53 class-order audit; no TensorRT, ROS, torch or GPU required."""
import argparse
import hashlib
import json
from pathlib import Path
import struct

EXPECTED = ["block350_red", "block350_blue", "top200"]
ROOT = Path("/data/workspace/nvwa_update/r9/runs")


def names_list(value):
    if isinstance(value, list) and all(isinstance(x, str) for x in value):
        return value
    if isinstance(value, dict):
        try:
            keys = sorted((int(k), k) for k in value)
            if [i for i, _ in keys] == list(range(len(keys))):
                names = [value[k] for _, k in keys]
                if all(isinstance(x, str) for x in names):
                    return names
        except (TypeError, ValueError):
            pass
    return None


def metadata(path):
    with path.open("rb") as f:
        prefix = f.read(4)
        if len(prefix) != 4:
            return None
        n = struct.unpack("<I", prefix)[0]
        if not 2 <= n <= 1024 * 1024 or n + 4 >= path.stat().st_size:
            return None
        payload = f.read(n)
    try:
        value = json.loads(payload)
    except (ValueError, UnicodeError):
        return None
    return value if isinstance(value, dict) else None


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def report_names(source, value):
    ordered = names_list(value)
    if ordered is None:
        print(f"  {source}: UNKNOWN (missing or unsupported names)")
        return "UNKNOWN"
    print(f"  {source}: {dict(enumerate(ordered))}")
    state = "MATCH" if ordered == EXPECTED else "MISMATCH"
    print(f"  class_order={state}")
    return state


def check_engine(task, path):
    print(f"\n[{task.upper()}] {path}")
    if not path.is_file():
        print("  ENGINE_MISSING")
        return "UNKNOWN"
    print(f"  SHA256: {sha256(path)}")
    info = metadata(path)
    if info is None:
        print("  No readable Ultralytics JSON metadata; raw engine class order UNKNOWN.")
        return "UNKNOWN"
    for key in ("task", "imgsz", "kpt_shape", "version", "args"):
        if key in info:
            print(f"  {key}: {info[key]}")
    state = report_names("engine names", info.get("names"))
    if info.get("task") is not None and info["task"] != task:
        print("  TASK_MISMATCH")
        return "MISMATCH"
    return state


def check_dataset(task, path):
    if path is None:
        return
    print(f"\n[{task.upper()} DATASET] {path}")
    try:
        import yaml
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        if not isinstance(data, dict):
            raise ValueError("expected YAML mapping")
        report_names("dataset names", data.get("names"))
        print(f"  nc: {data.get('nc', 'not declared')}")
        if task == "pose":
            print(f"  kpt_shape: {data.get('kpt_shape', 'not declared')}")
    except (ImportError, OSError, ValueError) as exc:
        print(f"  DATASET_UNKNOWN: {exc}")
    except Exception as exc:
        print(f"  DATASET_UNKNOWN: {exc}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pose", type=Path, default=ROOT / "r9_pose_v1_5_ft/weights/best.engine")
    parser.add_argument("--seg", type=Path, default=ROOT / "r9_seg_v1_5_ft/weights/best.engine")
    parser.add_argument("--pose-data", type=Path)
    parser.add_argument("--seg-data", type=Path)
    args = parser.parse_args()
    print("C++ expected:", dict(enumerate(EXPECTED)))
    states = [check_engine("pose", args.pose), check_engine("segment", args.seg)]
    check_dataset("pose", args.pose_data)
    check_dataset("seg", args.seg_data)
    print("\nENGINE CLASS ORDER:", "MISMATCH" if "MISMATCH" in states else
          "MATCH" if all(s == "MATCH" for s in states) else "UNKNOWN")
    print("Metadata agreement is not a check of label accuracy, raw outputs or geometry.")
    return 2 if "MISMATCH" in states else 1 if "UNKNOWN" in states else 0


if __name__ == "__main__":
    raise SystemExit(main())
