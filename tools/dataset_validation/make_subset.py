#!/usr/bin/env python3
"""从 tower_pose_68k 抽取分层子集，用于冒烟测试 / 小规模实验。

每个 profile 均匀取 N 张（默认 train 30 / val 9 / test 9 → 1020/306/306），
用**软链**引用原图与标签，不复制像素，秒级完成。

用法：
  python3 make_subset.py --src <tower_pose_68k> --dst <tower_pose_smoke> \
      --train 30 --val 9 --test 9 [--mode symlink|copy]
"""
from __future__ import annotations

import argparse
import shutil
import sys
from collections import defaultdict
from pathlib import Path

import yaml

SPLITS = ("train", "val", "test")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", type=Path, required=True)
    ap.add_argument("--dst", type=Path, required=True)
    ap.add_argument("--train", type=int, default=30, dest="n_train")
    ap.add_argument("--val", type=int, default=9, dest="n_val")
    ap.add_argument("--test", type=int, default=9, dest="n_test")
    ap.add_argument("--mode", choices=["symlink", "copy"], default="symlink")
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args()

    src_yaml = yaml.safe_load((a.src / "dataset.yaml").read_text(encoding="utf-8"))
    want = {"train": a.n_train, "val": a.n_val, "test": a.n_test}

    if a.dst.exists():
        if not a.force:
            print(f"目标已存在：{a.dst}（加 --force 重建）", file=sys.stderr)
            return 1
        shutil.rmtree(a.dst)

    # 按 profile 分组，保证 34 种塔都进子集
    per_profile: dict[str, dict[str, list[Path]]] = defaultdict(lambda: defaultdict(list))
    for split in SPLITS:
        for p in sorted((a.src / "images" / split).glob("*.jpg")):
            pid = p.stem.split("_")[0]            # p011_...
            per_profile[pid][split].append(p)

    total = defaultdict(int)
    for pid in sorted(per_profile):
        for split in SPLITS:
            imgs = per_profile[pid][split][: want[split]]
            for img in imgs:
                lbl = a.src / "labels" / split / f"{img.stem}.txt"
                if not lbl.exists():
                    print(f"缺标签：{lbl}", file=sys.stderr)
                    return 2
                d_img = a.dst / "images" / split / img.name
                d_lbl = a.dst / "labels" / split / lbl.name
                d_img.parent.mkdir(parents=True, exist_ok=True)
                d_lbl.parent.mkdir(parents=True, exist_ok=True)
                if a.mode == "symlink":
                    d_img.symlink_to(img.resolve())
                    d_lbl.symlink_to(lbl.resolve())
                else:
                    shutil.copy2(img, d_img)
                    shutil.copy2(lbl, d_lbl)
                total[split] += 1

    cfg = {
        "path": str(a.dst),
        "train": "images/train",
        "val": "images/val",
        "test": "images/test",
        "kpt_shape": src_yaml["kpt_shape"],
        "names": src_yaml["names"],
    }
    if "flip_idx" in src_yaml:
        cfg["flip_idx"] = src_yaml["flip_idx"]
    (a.dst / "dataset.yaml").write_text(
        "# 自动生成的冒烟子集，勿手工编辑：由 scripts/make_subset.py 产出\n"
        + yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False),
        encoding="utf-8")

    print(f"子集完成：{a.dst}  " + "  ".join(f"{s}={total[s]}" for s in SPLITS))
    profiles = len(per_profile)
    print(f"覆盖 profile：{profiles} 个，mode={a.mode}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
