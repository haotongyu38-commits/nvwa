#!/usr/bin/env python3
"""Offline B54 model export. Never overwrite existing weights or install dependencies."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import sys

ROOT = Path(__file__).resolve().parents[1]
MODELS = ROOT / "models/b54"
SPECS = {"box_pose": ("pose", 3, 31, 8), "box_seg": ("segment", 3, 39, None),
         "stone": ("detect", 1, 5, None), "logo": ("pose", 1, 32, 9)}

def trtexec():
    paths = [shutil.which("trtexec")]
    if os.environ.get("TENSORRT_ROOT"):
        paths.append(str(Path(os.environ["TENSORRT_ROOT"]) / "bin/trtexec"))
    paths.extend(["/usr/local/TensorRT-10.13.2.6/bin/trtexec", "/usr/src/tensorrt/bin/trtexec"])
    for p in paths:
        if p and Path(p).is_file() and os.access(p, os.X_OK):
            return p
    raise RuntimeError("找不到 trtexec；请检查现有 TensorRT 10 安装或设置 TENSORRT_ROOT")

def dims(t, onnx):
    if t.type.tensor_type.elem_type != onnx.TensorProto.FLOAT:
        raise ValueError(f"{t.name}: 必须使用 FP32 输入输出")
    shape = []
    for d in t.type.tensor_type.shape.dim:
        if not d.HasField("dim_value") or d.dim_value <= 0:
            raise ValueError(f"{t.name}: 不支持动态维度")
        shape.append(d.dim_value)
    return shape

def check_onnx(path, name, size):
    import onnx
    model = onnx.load(str(path))
    onnx.checker.check_model(model)
    g = model.graph
    inputs = [t for t in g.input if t.name not in {x.name for x in g.initializer}]
    if len(inputs) != 1 or dims(inputs[0], onnx) != [1,3,size,size]:
        raise ValueError(f"{name}: 需要固定 [1,3,{size},{size}] 输入")
    if name == "box_seg":
        out = {x.name: dims(x, onnx) for x in g.output}
        if inputs[0].name != "images" or set(out) != {"output0", "output1"}:
            raise ValueError("Seg 需要 images / output0 / output1")
        det, proto = out["output0"], out["output1"]
        if len(proto) != 4 or proto[:2] != [1,32]:
            raise ValueError(f"Seg prototype 格式错误: {proto}")
    else:
        if len(g.output) != 1:
            raise ValueError(f"{name}: 需要单个原始检测输出")
        det = dims(g.output[0], onnx)
    c = SPECS[name][2]
    if len(det) != 3 or det[0] != 1 or (det[1] == c) == (det[2] == c):
        raise ValueError(f"{name}: 原始输出需要 {c} 通道，实际 {det}")
    print(f"[通过] {name} ONNX: {size}x{size}, output={det}", flush=True)

def install(src, dst):
    if not src.is_file() or src.stat().st_size == 0:
        raise ValueError(f"输出不存在或为空: {src}")
    # Temp directory resides on the same filesystem. Hard link is atomic
    # and refuses to replace an existing destination.
    os.link(src, dst)

def export_one(name, size, args):
    folder = MODELS / name
    pt, onnx, engine = (folder / f"best.{suffix}" for suffix in ("pt","onnx","engine"))
    if not args.onnx_only and engine.exists():
        if not engine.is_file() or not engine.stat().st_size:
            raise ValueError(f"已有空文件或非文件: {engine}，请手动处理")
        if onnx.exists():
            check_onnx(onnx, name, size)
        print(f"[保留] {engine}（未执行 C++ 反序列化检查）", flush=True)
        return
    with tempfile.TemporaryDirectory(prefix=".export-", dir=folder) as tmp:
        tmp = Path(tmp)
        if not onnx.exists():
            if not pt.is_file() or not pt.stat().st_size:
                raise FileNotFoundError(f"请放入 {pt} 或 {onnx}")
            # Export from a private copy: original best.pt never modified.
            from ultralytics import YOLO
            source = tmp / "best.pt"
            shutil.copy2(pt, source)
            model = YOLO(str(source))
            task, nc, _, kpts = SPECS[name]
            if model.task != task or len(model.names) != nc:
                raise ValueError(f"{name}: 需要 task={task}, nc={nc}; 实际 {model.task}, nc={len(model.names)}")
            if kpts is not None and list(model.model.model[-1].kpt_shape) != [kpts,3]:
                raise ValueError(f"{name}: 需要 {kpts} 个 xy+confidence 关键点")
            exported = Path(model.export(format="onnx", imgsz=size, batch=1,
                dynamic=False, half=False, nms=False, simplify=False, opset=17, device=args.device))
            check_onnx(exported, name, size)
            install(exported, onnx)
        else:
            check_onnx(onnx, name, size)
        if args.onnx_only:
            return
        out = tmp / "best.engine"
        subprocess.run([trtexec(), f"--onnx={onnx}", f"--saveEngine={out}",
            "--fp16", "--skipInference"], check=True)
        # Smoke test the actual plan on this GPU before publishing it.
        subprocess.run([trtexec(), f"--loadEngine={out}", "--warmUp=200", "--duration=1"], check=True)
        install(out, engine)
        print(f"[完成] {engine}", flush=True)

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("model", choices=["all", *SPECS], default="all", nargs="?")
    p.add_argument("--onnx-only", action="store_true")
    p.add_argument("--device", default="cpu", help="ONNX export device (TensorRT uses local GPU)")
    p.add_argument("--check", action="store_true", help="List local model files without loading weights")
    a = p.parse_args()
    import yaml
    cfg = yaml.safe_load((MODELS / "export.yaml").read_text())
    sizes = {name: cfg[name]["imgsz"] for name in SPECS}
    if any(type(s) is not int or s < 128 or s > 2048 or s % 32 for s in sizes.values()):
        raise ValueError("imgsz must be a multiple of 32 in [128,2048]")
    if sizes["box_pose"] != sizes["box_seg"]:
        raise ValueError("Box Pose / Seg 必须具有相同输入尺寸")
    selected = list(SPECS) if a.model == "all" else [a.model]
    failed = []
    for name in selected:
        if a.check:
            for ext in ("pt","onnx","engine"):
                f = MODELS/name/f"best.{ext}"
                print(f"{'OK' if f.is_file() and f.stat().st_size else '--'}  {f}")
            continue
        try:
            export_one(name, sizes[name], a)
        except Exception as e:
            failed.append(name)
            print(f"[失败] {name}: {e}", file=sys.stderr, flush=True)
    if failed:
        print("未完成: " + ", ".join(failed), file=sys.stderr)
    return int(bool(failed))

if __name__ == "__main__":
    sys.exit(main())
