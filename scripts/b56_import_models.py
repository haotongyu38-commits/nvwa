#!/usr/bin/env python3
"""Copy verified R9 exports into the independent B56 model directory."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile

ROOT = Path(__file__).resolve().parents[1]
NAMES = ("r9_box_detect_cls_fp16", "r9_box_instance_seg_fp16", "r9_cube_kpt8_roi_fp16")

def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("export_dir", type=Path)
    a = p.parse_args()
    src = a.export_dir.resolve(strict=True)
    dest = ROOT / "models/b56/r9"
    if not (src / "EXPORT_PASS.txt").is_file():
        raise SystemExit("Export PASS marker missing")
    checks = {}
    for line in (src / "SHA256SUMS").read_text().splitlines():
        fields = line.split(maxsplit=1)
        if len(fields) == 2:
            checks[fields[1].lstrip("*").removeprefix("./")] = fields[0].lower()
    required = [name + ext for name in NAMES for ext in (".engine", ".json")]
    for name in required:
        path = src / name
        if not path.is_file() or path.stat().st_size == 0:
            raise SystemExit("Missing file: " + str(path))
        if name not in checks or digest(path) != checks[name]:
            raise SystemExit("SHA256 missing or mismatch: " + name)
        if name.endswith(".json"):
            json.loads(path.read_text())
    dest.mkdir(parents=True, exist_ok=True)
    # Precheck every destination, so mismatched weights never get overwritten.
    for name in required:
        path = dest / name
        if path.exists() and digest(path) != checks[name]:
            raise SystemExit("Refusing to overwrite different model: " + str(path))
    for name in required:
        path = dest / name
        if path.exists():
            continue
        with tempfile.NamedTemporaryFile(dir=dest, delete=False) as temp:
            tmp = Path(temp.name)
        try:
            shutil.copyfile(src / name, tmp)
            if digest(tmp) != checks[name]:
                raise SystemExit("Copy checksum failed: " + name)
            os.link(tmp, path)  # exclusive creation, never overwrites
        finally:
            tmp.unlink(missing_ok=True)
    print("PASS: verified and installed six R9 model/manifest files into", dest)

if __name__ == "__main__":
    main()
