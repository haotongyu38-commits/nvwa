#!/usr/bin/env python3
"""先验点云的来源与版本校验（A53-03）。

为什么需要这个检查
------------------
先验点云是"定位对不对"的唯一裁判。图错了，GICP 依然会收敛得很好，
依然会给出 inlier、协方差、fitness 全都漂亮的证据——只是位姿对的不是真实场地。
所以"用的是哪张图"必须能被独立核对，而不是靠记忆。

仓库里 `pcd/reality/*.pcd` 与上游 pb2025 示例（实验室楼）md5 一致，**不是赛场**。
拿它当赛场地图，系统会稳定地把自己定位到一个不存在的房间里，
而且没有任何一个下游指标会报警。

判据
----
每张允许使用的先验图必须有一份 manifest：

    field/prior_map_manifests/<sha256 前 16 位>.yaml

    source_class: field_survey | lab_scan | synthetic | upstream_sample
    sha256: <64 位>
    frame_id: map
    captured_at: '2026-11-20T10:00:00+08:00'
    sensor: MID360
    operator: <谁采的>
    notes: <可选的补充>

规则：
  * `competition` 用途只接受 `field_survey`，且 sha256 必须与文件实际值一致；
  * `lab` 接受 `lab_scan` / `synthetic` / `field_survey`；
  * `upstream_sample` **任何用途都拒绝**——它是别人的实验室，不是我们的场地；
  * 没有 manifest = UNKNOWN，不是"默认能用"。

用法
----
    python3 scripts/check_prior_map.py --pcd map.pcd --purpose competition
    python3 scripts/check_prior_map.py --pcd map.pcd            # 默认 lab
    python3 scripts/check_prior_map.py --list

退出码：0 = 通过，1 = 拒绝，2 = 参数/文件错误。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
MANIFEST_DIR = ROOT / "field" / "prior_map_manifests"

# 允许的用途 -> 可接受来源类别
ALLOWED_SOURCES = {
    "competition": {"field_survey"},
    "lab": {"field_survey", "lab_scan", "synthetic"},
    "offline": {"field_survey", "lab_scan", "synthetic"},
}
ALL_SOURCES = {"field_survey", "lab_scan", "synthetic", "upstream_sample"}


def sha256_of(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def display_path(path: pathlib.Path) -> str:
    """尽量显示仓库内相对路径；仓库外的（例如测试用的临时目录）显示绝对路径。"""
    try:
        return str(path.relative_to(ROOT))
    except ValueError:
        return str(path)


def parse_manifest(text: str) -> dict:
    """极简 YAML 读取：只支持 `key: value` 和 `#` 注释。

    不引入 PyYAML 依赖，并且**故意不肯猜**：解析不了就报错，
    而不是当成空 manifest 悄悄放行。
    """
    data: dict[str, str] = {}
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        if ":" not in line:
            raise ValueError(f"无法解析的 manifest 行：{raw!r}")
        key, _, value = line.partition(":")
        value = value.strip()
        if value[:1] in {"'", '"'} and value[-1:] == value[:1] and len(value) >= 2:
            value = value[1:-1]
        data[key.strip()] = value
    return data


def check(pcd: pathlib.Path, purpose: str, manifest_dir: pathlib.Path = MANIFEST_DIR) -> tuple[bool, str, dict]:
    # 用途先校验：写错的用途是调用方 bug，不该被"文件不存在"掩盖。
    if purpose not in ALLOWED_SOURCES:
        return False, "UNKNOWN_PURPOSE", {"purpose": purpose}
    if not pcd.is_file():
        return False, "PCD_NOT_FOUND", {}

    actual = sha256_of(pcd)
    manifest_path = manifest_dir / f"{actual[:16]}.yaml"
    if not manifest_path.is_file():
        return False, "PRIOR_MAP_UNVERIFIED", {
            "sha256": actual,
            "expected_manifest": display_path(manifest_path),
            "hint": "这张图的来源没有记录。没有记录不等于能用。",
        }

    try:
        manifest = parse_manifest(manifest_path.read_text(encoding="utf-8"))
    except ValueError as exc:
        return False, "PRIOR_MAP_MANIFEST_INVALID", {"detail": str(exc)}

    source_class = manifest.get("source_class", "")
    if source_class not in ALL_SOURCES:
        return False, "PRIOR_MAP_MANIFEST_INVALID", {
            "detail": f"source_class={source_class!r} 不在允许集合 {sorted(ALL_SOURCES)} 内",
        }

    recorded = manifest.get("sha256", "")
    if recorded != actual:
        return False, "PRIOR_MAP_SHA_MISMATCH", {
            "recorded": recorded,
            "actual": actual,
            "note": "manifest 与文件不是同一份，说明其中一方被换过。",
        }

    if source_class == "upstream_sample":
        return False, "PRIOR_MAP_IS_UPSTREAM_SAMPLE", {
            "detail": "这是上游 pb2025 示例（别人的实验室楼），不是我们的场地。"
                      "用它做定位会得到自洽但完全错误的位姿。",
        }

    if source_class not in ALLOWED_SOURCES[purpose]:
        return False, "PRIOR_MAP_UNSUITABLE_FOR_PURPOSE", {
            "purpose": purpose,
            "source_class": source_class,
            "allowed": sorted(ALLOWED_SOURCES[purpose]),
            "note": "实验室扫描图不能用于比赛场地定位。",
        }

    return True, "OK", {
        "sha256": actual,
        "source_class": source_class,
        "frame_id": manifest.get("frame_id", "UNKNOWN"),
        "captured_at": manifest.get("captured_at", "UNKNOWN"),
        "sensor": manifest.get("sensor", "UNKNOWN"),
        "manifest": display_path(manifest_path),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="先验点云来源与版本校验")
    parser.add_argument("--pcd", type=pathlib.Path, help="先验点云路径")
    parser.add_argument("--purpose", default="lab", choices=sorted(ALLOWED_SOURCES))
    parser.add_argument("--manifest-dir", type=pathlib.Path, default=MANIFEST_DIR)
    parser.add_argument("--list", action="store_true", help="列出已登记的 manifest")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)

    if args.list:
        if not args.manifest_dir.is_dir():
            print(f"没有 manifest 目录：{args.manifest_dir}")
            return 0
        for item in sorted(args.manifest_dir.glob("*.yaml")):
            try:
                m = parse_manifest(item.read_text(encoding="utf-8"))
            except ValueError as exc:
                print(f"{item.name}: INVALID ({exc})")
                continue
            print(
                f"{item.name}: {m.get('source_class', '?')} "
                f"frame={m.get('frame_id', '?')} captured={m.get('captured_at', '?')}"
            )
        return 0

    if args.pcd is None:
        parser.error("需要 --pcd，或用 --list 查看已登记的图")

    ok, reason, detail = check(args.pcd, args.purpose, args.manifest_dir)
    if args.json:
        print(json.dumps({"ok": ok, "reason": reason, "detail": detail}, ensure_ascii=False, indent=2))
    else:
        print(f"{'通过' if ok else '拒绝'}：{reason}")
        for key, value in detail.items():
            print(f"  {key}: {value}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
