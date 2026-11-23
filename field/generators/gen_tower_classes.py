#!/usr/bin/env python3
"""生成/校验“塔结构类别”的官方配置镜像。

三个数字必须分清楚，混用就会出事故（详见 docs/rules/tower_taxonomy_30_vs_34.md）：

  * 30 —— 结构类别数（R8 `tower_taxonomy.py` 的 `TOWER_CLASSES`），**权威**；
  * 3  —— YOLO 训练类别数（block350_red / block350_blue / top200）；
  * 34 —— 数据集采集 profile 数 = 30 结构类别 + 4 个 `*_SHIFT` 两层偏移 profile。

用法：
  python3 field/generators/gen_tower_classes.py --emit
  python3 field/generators/gen_tower_classes.py --check
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Any

import yaml

REPO = Path(__file__).resolve().parent.parent.parent
TAXONOMY_DIR = REPO / "nvwa_br/nvwa_br_perception/tower_structure"
OUT_YAML = REPO / "field/official_reference/tower_classes_official.yaml"

# 数据集 profile：来自 tower_pose_68k/metadata/split_manifest.csv 的 profile_id/profile_name
# （68000 行、34 个不同 profile，各 2000 帧）。这里只做"名单与释义"的登记。
DATASET_PROFILES: list[tuple[int, str, str]] = [
    (1, "R", "单层红"),
    (2, "B", "单层蓝"),
    (3, "RR", "两层红红"),
    (4, "RR_SHIFT", "两层红红 + 上层水平偏移（*_SHIFT 采集 profile，不是新结构类别）"),
    (5, "RB", "两层红蓝"),
    (6, "RB_SHIFT", "两层红蓝 + 上层水平偏移（采集 profile）"),
    (7, "BR", "两层蓝红"),
    (8, "BR_SHIFT", "两层蓝红 + 上层水平偏移（采集 profile）"),
    (9, "BB", "两层蓝蓝"),
    (10, "BB_SHIFT", "两层蓝蓝 + 上层水平偏移（采集 profile）"),
]
_TWO_LAYER = ["RR", "RB", "BR", "BB"]
_TOP_VARIANTS = ["TOP_R", "TOP_B", "TOP_MIXED_RED_POS_X", "TOP_MIXED_RED_NEG_X",
                 "TOP_MIXED_RED_POS_Y", "TOP_MIXED_RED_NEG_Y"]
_offset = 11
for _order in _TWO_LAYER:
    for _variant in _TOP_VARIANTS:
        DATASET_PROFILES.append((_offset, f"{_order}_{_variant}", f"{_order} + {_variant}"))
        _offset += 1


def load_taxonomy() -> Any:
    sys.path.insert(0, str(TAXONOMY_DIR))
    import tower_taxonomy  # noqa: PLC0415  （延迟导入：脚本要能在没有 ROS 的环境跑）
    return tower_taxonomy


def build_document() -> dict[str, Any]:
    taxonomy = load_taxonomy()
    structural = [taxonomy.TOWER_CLASSES[name].as_dict() for name in taxonomy.TOWER_CLASSES]
    shift = [name for _, name, _ in DATASET_PROFILES if name.endswith("_SHIFT")]
    return {
        "meta": {
            "generated": True,
            "generator": "field/generators/gen_tower_classes.py",
            "source_of_truth": "nvwa_br/nvwa_br_perception/tower_structure/tower_taxonomy.py",
            "note": "自动生成的镜像，禁止手改；改类别请改 tower_taxonomy.py 后重新 --emit。",
            "counts": {
                "structural_classes": len(structural),
                "yolo_classes": len(taxonomy.YOLO_CLASSES),
                "dataset_profiles": len(DATASET_PROFILES),
                "shift_profiles": len(shift),
            },
            "reconciliation": (
                "34 = 30 结构类别 + 4 个 *_SHIFT 采集 profile。*_SHIFT 只是采集时让上层相对下层"
                "平移，用来覆盖堆叠误差，**不是**第 31~34 个结构类别；计分与塔顶判定一律按 30 类。"
            ),
        },
        "yolo_classes": taxonomy.YOLO_CLASSES,
        "kpt_shape": list(taxonomy.KPT_SHAPE),
        "structural_classes": structural,
        "dataset_profiles": [
            {"id": pid, "name": name, "describe": describe}
            for pid, name, describe in DATASET_PROFILES
        ],
    }


def render(document: dict[str, Any]) -> str:
    header = (
        "# 本文件由 field/generators/gen_tower_classes.py 自动生成，禁止手改。\n"
        "# 结构类别唯一来源：nvwa_br/nvwa_br_perception/tower_structure/tower_taxonomy.py\n"
        "# 校验：python3 field/generators/gen_tower_classes.py --check\n"
    )
    return header + yaml.safe_dump(document, allow_unicode=True, sort_keys=False, width=100)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--emit", action="store_true")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()

    document = build_document()
    generated = render(document)
    counts = document["meta"]["counts"]

    if args.emit:
        OUT_YAML.parent.mkdir(parents=True, exist_ok=True)
        OUT_YAML.write_text(generated, encoding="utf-8")
        print(f"已生成 {OUT_YAML.relative_to(REPO)}：{counts}")
        return 0

    if args.check:
        if not OUT_YAML.is_file():
            print("官方类别镜像不存在，先跑 --emit", file=sys.stderr)
            return 2
        if OUT_YAML.read_text(encoding="utf-8") != generated:
            print("tower_classes_official.yaml 与 tower_taxonomy.py 不一致，请重新 --emit",
                  file=sys.stderr)
            return 1
        if counts["structural_classes"] != 30:
            print(f"结构类别数变了（{counts['structural_classes']} != 30）：先确认规则再改测试",
                  file=sys.stderr)
            return 1
        print(f"类别配置一致：{counts}")
        return 0

    parser.print_help()
    return 0


if __name__ == "__main__":
    sys.exit(main())
