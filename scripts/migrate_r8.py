#!/usr/bin/env python3
"""把 R8（nvwa_update）的 Python 资产复制进 nvwa 工作区并按工作书重新归位。

铁律：源仓库 /data/workspace/nvwa_update **只读**，只做复制，不改源。

归位依据（工作书第四节）：
  capture/     -> tools/rgbd_capture/                 采集与回放
  evaluation/  -> tools/dataset_validation/           数据集体检
  taxonomy/    -> nvwa_br/nvwa_br_perception/tower_structure/   结构分类（30/34 类）
  pose/        -> nvwa_common/nvwa_geometry/reference/ 8 点 PnP 参考实现（Python 真值）
  docs/        -> docs/r8_reference/                  R8 规格书（关键点/标注/坐标系）
  scripts/     -> tools/scripts_r8/                   R8 训练/预测脚本（不参与构建）
"""
from __future__ import annotations

import os
import shutil
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
R8 = Path(os.environ.get("NVWA_R8_ROOT", "/data/workspace/nvwa_update/r8")).resolve()

SKIP_DIRS = {"__pycache__", ".pytest_cache", "datasets", "runs", "raw", "reports"}

# (源相对路径, 目标相对路径)。目录会整份复制，文件会单份复制。
MAPPING: list[tuple[str, str]] = [
    ("capture/capture_rgbd.py", "tools/rgbd_capture/capture_rgbd.py"),
    ("capture/verify_session.py", "tools/rgbd_capture/verify_session.py"),
    ("capture/test_capture_args.py", "tools/rgbd_capture/test_capture_args.py"),
    ("capture/capture.sh", "tools/rgbd_capture/capture.sh"),
    ("capture/kinect_up.sh", "tools/rgbd_capture/kinect_up.sh"),
    ("capture/shoot_all.sh", "tools/rgbd_capture/shoot_all.sh"),
    ("capture/scenarios.yaml", "tools/rgbd_capture/scenarios.yaml"),
    ("capture/profiles.yaml", "tools/rgbd_capture/profiles.yaml"),
    ("evaluation/inspect_batch.py", "tools/dataset_validation/inspect_batch.py"),
    ("evaluation/test_inspect_batch.py", "tools/dataset_validation/test_inspect_batch.py"),
    ("scripts/make_subset.py", "tools/dataset_validation/make_subset.py"),
    ("taxonomy/tower_taxonomy.py", "nvwa_br/nvwa_br_perception/tower_structure/tower_taxonomy.py"),
    ("taxonomy/tower_classes.yaml", "nvwa_br/nvwa_br_perception/tower_structure/tower_classes.yaml"),
    ("taxonomy/capture_plan.py", "nvwa_br/nvwa_br_perception/tower_structure/capture_plan.py"),
    ("taxonomy/test_tower_taxonomy.py", "nvwa_br/nvwa_br_perception/tower_structure/test_tower_taxonomy.py"),
    ("taxonomy/test_capture_plan.py", "nvwa_br/nvwa_br_perception/tower_structure/test_capture_plan.py"),
    ("pose/pose_solver.py", "nvwa_common/nvwa_geometry/reference/pose_solver.py"),
    ("pose/test_pose_solver.py", "nvwa_common/nvwa_geometry/reference/test_pose_solver.py"),
    ("docs/keypoint_pose_spec.md", "docs/r8_reference/keypoint_pose_spec.md"),
    ("docs/tower_taxonomy.md", "docs/r8_reference/tower_taxonomy.md"),
    ("docs/annotation_guidelines.md", "docs/r8_reference/annotation_guidelines.md"),
    ("docs/reference_frame.md", "docs/r8_reference/reference_frame.md"),
]


def copy_file(src: Path, dest: Path) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dest)


def main() -> int:
    if not R8.is_dir():
        print(f"R8 根目录不存在：{R8}", file=sys.stderr)
        return 2
    copied = 0
    missing: list[str] = []
    for src_rel, dest_rel in MAPPING:
        src = R8 / src_rel
        dest = REPO / dest_rel
        if not src.exists():
            missing.append(src_rel)
            continue
        if R8 not in src.resolve().parents:
            print(f"拒绝：源不在只读仓库内：{src}", file=sys.stderr)
            return 2
        if src.is_dir():
            for path in sorted(src.rglob("*")):
                if path.is_dir() or any(p in SKIP_DIRS for p in path.parts):
                    continue
                copy_file(path, dest / path.relative_to(src))
                copied += 1
        else:
            copy_file(src, dest)
            copied += 1
        print(f"{src_rel} -> {dest_rel}")
    if missing:
        print("缺失（R8 里没有这些文件，需要核对）：" + ", ".join(missing), file=sys.stderr)
    print(f"共复制 {copied} 个文件")

    # R8 的 shell 脚本按相对路径找兄弟脚本，复制后在目标目录里保留可执行位。
    for script in (REPO / "tools").rglob("*.sh"):
        script.chmod(0o755)
    return 0


if __name__ == "__main__":
    sys.exit(main())
