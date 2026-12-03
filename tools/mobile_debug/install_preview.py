#!/usr/bin/env python3
"""Guarded optional adapter: final canvases only. Dry-run unless --apply is passed."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import secrets
import sys
import time

BASE = "nvwa_br/nvwa_br_tensorrt"
HEADER = "nvwa_mobile_preview.hpp"
ANCHORS = {
    BASE + "/src/b54_live_node.cpp":
        ("cv::imshow(win,out);", 'nvwa_mobile::publish(out,"box");cv::imshow(win,out);'),
    BASE + "/src/b54_aux_view.cpp":
        ("cv::imshow(title,canvas);", 'nvwa_mobile::publish(canvas,"aux");cv::imshow(title,canvas);'),
    "nvwa_optical_tag/src/br_apriltag_preview.cpp":
        ("cv::imshow(window_,*held);", 'nvwa_mobile::publish(*held,"aux");cv::imshow(window_,*held);'),
}

def digest(data):
    return hashlib.sha256(data).hexdigest()

class ChangePlan(dict):
    """Carry the exact original bytes so concurrent edits cannot be overwritten."""
    def __init__(self):
        super().__init__()
        self.originals = {}

def plan(repo):
    changes = ChangePlan()
    header = Path(__file__).with_name(HEADER).read_bytes()
    for relative, (old, new) in ANCHORS.items():
        path = repo / relative
        if not path.is_file():
            raise ValueError("缺少 " + relative + "，尚未修改文件")
        original = path.read_bytes()
        changes.originals[relative] = original
        content = original.decode("utf-8")
        include = '#include "' + HEADER + '"'
        if content.count(new) == 1 and content.count(include) == 1:
            continue
        if content.count(old) != 1 or "nvwa_mobile::publish" in content or include in content:
            raise ValueError(relative + " 绘制接口不匹配，请手工适配；尚未修改文件")
        changes[relative] = (include + "\n" + content.replace(old, new)).encode()
    for relative in (BASE + "/src/" + HEADER, "nvwa_optical_tag/src/" + HEADER):
        path = repo / relative
        if path.exists() and path.read_bytes() != header:
            raise ValueError(relative + " 已有不同版本，拒绝覆盖")
        if not path.exists():
            changes.originals[relative] = None
            changes[relative] = header
    for relative in (BASE + "/CMakeLists.txt", "nvwa_optical_tag/CMakeLists.txt"):
        original = (repo / relative).read_bytes()
        changes.originals[relative] = original
        content = original.decode("utf-8")
        def add(match):
            value = match.group(0)
            if "COMPONENTS" not in value:
                raise ValueError("OpenCV COMPONENTS 接口不匹配")
            return value if re.search(r"\bimgcodecs\b", value) else value[:-1] + " imgcodecs)"
        updated, count = re.subn(r"find_package\(OpenCV\b[^)]*\)", add, content)
        if not count:
            raise ValueError(relative + " 缺少 OpenCV 配置")
        if updated != content:
            changes[relative] = updated.encode()
    return changes

def apply(repo, changes):
    originals = {relative: changes.originals[relative] for relative in changes}
    for relative, original in originals.items():
        target = repo / relative
        actual = target.read_bytes() if target.exists() else None
        if actual != original:
            raise ValueError(relative + " 在检查后被修改，拒绝覆盖")
    backup = repo / ".nvwa-mobile-backups" / (time.strftime("%Y%m%d_%H%M%S") + "_" + secrets.token_hex(3))
    backup.mkdir(parents=True, exist_ok=False)
    manifest = {}
    for relative, content in changes.items():
        old = originals[relative]
        manifest[relative] = {"existed": old is not None, "after": digest(content)}
        if old is not None:
            destination = backup / relative
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes(old)
    (backup / "manifest.json").write_text(json.dumps(manifest, indent=2))
    written = []
    try:
        for relative, content in changes.items():
            target = repo / relative
            actual = target.read_bytes() if target.exists() else None
            if actual != originals[relative]:
                raise ValueError(relative + " 在安装期间发生变化，停止并回滚")
            written.append(relative)
            target.write_bytes(content)
    except BaseException:
        for relative in reversed(written):
            if originals[relative] is None:
                (repo / relative).unlink(missing_ok=True)
            else:
                (repo / relative).write_bytes(originals[relative])
        raise
    return backup

def restore(repo, backup):
    backup = backup.resolve()
    if backup.parent != (repo / ".nvwa-mobile-backups").resolve():
        raise ValueError("请选择该工作区内的备份目录")
    manifest = json.loads((backup / "manifest.json").read_text())
    for relative, record in manifest.items():
        path = (repo / relative).resolve()
        if not path.is_relative_to(repo):
            raise ValueError("非法备份路径")
        if not path.is_file() or digest(path.read_bytes()) != record["after"]:
            raise ValueError(relative + " 安装后被修改；拒绝覆盖，请手动合并")
    for relative, record in manifest.items():
        path = repo / relative
        if record["existed"]:
            path.write_bytes((backup / relative).read_bytes())
        else:
            path.unlink()

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--repo", required=True, type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--apply", action="store_true")
    mode.add_argument("--restore", type=Path)
    args = parser.parse_args()
    repo = args.repo.resolve()
    try:
        if args.restore:
            restore(repo, args.restore)
            print("已恢复，请重新编译界面")
            return
        changes = plan(repo)
        if not changes:
            print("已安装相同版本，无需修改")
            return
        print("\n".join(changes))
        if not args.apply:
            print("\n检查通过；添加 --apply 安装并自动备份")
            return
        backup = apply(repo, changes)
        print("\n已安装，备份：" + str(backup) + "\n请重新编译视觉与光学界面")
    except (OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(2)

if __name__ == "__main__":
    main()
