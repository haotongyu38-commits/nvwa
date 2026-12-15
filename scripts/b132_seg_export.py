#!/usr/bin/env python3
"""B132/R9 分割引擎：契约自检 + 导出（不安装、不覆盖任何现有文件）。

背景（代码里是硬契约，不是约定）：
    tensorrt_box_pipeline_node.cpp:233
        SegEngine(seg_path, "images", "output0", "output1", 3, 32)
    trt_seg_runtime.hpp:32   isR9Layout() 要求
        width==640 && height==640 && anchors==8400 && channels_first
        && channels==39 (=4+3+32) && proto==160x160
    不满足 → 节点启动即抛
        "B56 requires R9 640 Detect [1,31,8400] and Seg [1,39,8400]+[1,32,160,160]"

用法：
    # 1) 只读检查现有/新引擎是否符合契约
    python scripts/b132_seg_export.py --inspect models/b56/r9/r9_box_instance_seg_fp16.engine

    # 2) 从 .pt 导出 ONNX → 校验 → 建 fp16 engine → 冒烟 → 再检查（输出到指定目录，不安装）
    python scripts/b132_seg_export.py --export /path/new_seg.pt --out-dir /tmp/b131_seg_export

必须在装了 tensorrt + onnx 的环境跑（本机是 conda env `yolo12`）。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

IMGSZ = 640
CLASSES = 3
MASK_COEF = 32
CHANNELS = 4 + CLASSES + MASK_COEF          # 39
ANCHORS = (IMGSZ // 8) ** 2 + (IMGSZ // 16) ** 2 + (IMGSZ // 32) ** 2   # 8400
PROTO = IMGSZ // 4                          # 160
TRTEXEC_CANDIDATES = ["trtexec", "/usr/local/TensorRT-10.13.2.6/bin/trtexec",
                      "/usr/src/tensorrt/bin/trtexec"]


def trtexec() -> str:
    import os
    import shutil
    for p in TRTEXEC_CANDIDATES:
        found = shutil.which(p) if not p.startswith("/") else (p if os.access(p, os.X_OK) else None)
        if found:
            return found
    raise SystemExit("找不到 trtexec")


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for blk in iter(lambda: f.read(1 << 20), b""):
            h.update(blk)
    return h.hexdigest()


# ------------------------------------------------------------------ 检查
def inspect_engine(path: Path) -> bool:
    import tensorrt as trt
    logger = trt.Logger(trt.Logger.ERROR)
    with path.open("rb") as f, trt.Runtime(logger) as rt:
        engine = rt.deserialize_cuda_engine(f.read())
    if engine is None:
        print(f"[FAIL] 无法反序列化（TensorRT 版本/{path}）")
        return False
    print(f"[引擎] {path}  ({path.stat().st_size/1e6:.1f} MB, sha256 {digest(path)[:16]}…)")
    ok = True
    in_shape = det_shape = proto_shape = None
    for i in range(engine.num_io_tensors):
        name = engine.get_tensor_name(i)
        mode = engine.get_tensor_mode(name)
        shape = tuple(int(x) for x in engine.get_tensor_shape(name))
        dtype = engine.get_tensor_dtype(name)
        kind = "输入" if mode == trt.TensorIOMode.INPUT else "输出"
        print(f"   {kind} {name:10s} {str(shape):28s} {dtype}")
        if mode == trt.TensorIOMode.INPUT:
            in_shape = shape
        elif name == "output0":
            det_shape = shape
        elif name == "output1":
            proto_shape = shape

    def require(cond, msg):
        nonlocal ok
        print(("   ✓ " if cond else "   ✗ ") + msg)
        ok = ok and bool(cond)

    require(in_shape == (1, 3, IMGSZ, IMGSZ),
            f"输入必须是 [1,3,{IMGSZ},{IMGSZ}]，实际 {in_shape}")
    require(det_shape is not None and len(det_shape) == 3 and det_shape[0] == 1
            and det_shape[1] == CHANNELS and det_shape[2] == ANCHORS,
            f"output0 必须是 [1,{CHANNELS},{ANCHORS}]（channels_first），实际 {det_shape}")
    require(proto_shape == (1, MASK_COEF, PROTO, PROTO),
            f"output1 必须是 [1,{MASK_COEF},{PROTO},{PROTO}]，实际 {proto_shape}")
    names = {engine.get_tensor_name(i) for i in range(engine.num_io_tensors)}
    require(names == {"images", "output0", "output1"},
            f"张量名必须正好是 images/output0/output1，实际 {sorted(names)}")
    print("[契约] " + ("PASS —— 可以上 b131" if ok else "FAIL —— 直接换会启动即抛"))
    return ok


# ------------------------------------------------------------------ 导出
def check_onnx(onnx_path: Path) -> bool:
    import onnx
    m = onnx.load(str(onnx_path))
    onnx.checker.check_model(m)
    g = m.graph
    init = {x.name for x in g.initializer}
    ins = [t for t in g.input if t.name not in init]
    outs = {t.name: [d.dim_value for d in t.type.tensor_type.shape.dim] for t in g.output}
    ok = True

    def req(cond, msg):
        nonlocal ok
        print(("   ✓ " if cond else "   ✗ ") + msg)
        ok = ok and bool(cond)

    req(len(ins) == 1 and ins[0].name == "images", f"单输入 images，实际 {[t.name for t in ins]}")
    req(set(outs) == {"output0", "output1"}, f"输出名 output0/output1，实际 {sorted(outs)}")
    req(outs.get("output0") == [1, CHANNELS, ANCHORS], f"output0=[1,{CHANNELS},{ANCHORS}]，实际 {outs.get('output0')}")
    req(outs.get("output1") == [1, MASK_COEF, PROTO, PROTO], f"output1=[1,{MASK_COEF},{PROTO},{PROTO}]，实际 {outs.get('output1')}")
    # 通道顺序：ultralytics 原始输出是 [1,4+nc+32,A]；若被导成 [1,A,39] 就不合格
    req(outs.get("output0") != [1, ANCHORS, CHANNELS],
        "确认不是转置过的 [1,8400,39]（C++ 侧用 channels_first 分支）")
    print("[ONNX] " + ("PASS" if ok else "FAIL"))
    return ok


def trt_env() -> dict:
    """trtexec 必须有 TensorRT 的运行库；conda yolo12 环境提供 CUDA。"""
    import os
    env = dict(os.environ)
    libs = []
    trt = os.environ.get("TENSORRT_ROOT") or "/usr/local/TensorRT-10.13.2.6"
    if Path(trt, "lib").is_dir():
        libs.append(str(Path(trt, "lib")))
    old = env.get("LD_LIBRARY_PATH", "")
    env["LD_LIBRARY_PATH"] = ":".join(libs + ([old] if old else []))
    return env


def export(pt: Path, out_dir: Path, device: str) -> int:
    from ultralytics import YOLO
    out_dir.mkdir(parents=True, exist_ok=True)
    model = YOLO(str(pt))
    if model.task != "segment":
        raise SystemExit(f"需要 segment 模型，实际 task={model.task}")
    if len(model.names) != CLASSES:
        raise SystemExit(f"需要 {CLASSES} 类，实际 {len(model.names)}: {model.names}")
    names = [model.names[i] for i in range(len(model.names))]
    expect = ["block350_red", "block350_blue", "top200"]
    if names != expect:
        raise SystemExit(f"类别顺序必须是 {expect}（C++ 里 0/1/2 是硬编码），实际 {names}")
    print(f"[类别] {names} ✓ 与 tensorrt_box_pipeline_node.cpp:536 一致")

    onnx_path = Path(model.export(
        format="onnx", imgsz=IMGSZ, batch=1, dynamic=False, half=False,
        nms=False, simplify=False, opset=17, device=device))
    if onnx_path.parent.resolve() != out_dir.resolve():
        moved = out_dir / onnx_path.name
        onnx_path.replace(moved)
        onnx_path = moved
    print(f"[ONNX] {onnx_path}")
    if not check_onnx(onnx_path):
        raise SystemExit("ONNX 契约不合格，停止")
    engine_path = out_dir / "r9_box_instance_seg_fp16.engine"
    print(f"[trtexec] 构建 fp16 engine → {engine_path}")
    subprocess.run([trtexec(), f"--onnx={onnx_path}", f"--saveEngine={engine_path}",
                    "--fp16", "--skipInference"], check=True, env=trt_env())
    print("[trtexec] 冒烟（本机 GPU 反序列化 + 跑 1 秒）")
    subprocess.run([trtexec(), f"--loadEngine={engine_path}", "--warmUp=200",
                    "--duration=1"], check=True, env=trt_env())
    ok = inspect_engine(engine_path)
    meta = {
        "format": "yolov11_seg",
        "classes": names,
        "imgsz": IMGSZ,
        "input": [1, 3, IMGSZ, IMGSZ],
        "outputs": {"output0": [1, CHANNELS, ANCHORS], "output1": [1, MASK_COEF, PROTO, PROTO]},
        "mask_coefficients": MASK_COEF,
        "task": "segment",
        "source_pt": str(pt.resolve()),
        "source_pt_sha256": digest(pt),
        "engine_sha256": digest(engine_path),
        "engine_bytes": engine_path.stat().st_size,
        "tensorrt": __import__("tensorrt").__version__,
        "contract_ok": ok,
    }
    (out_dir / "r9_box_instance_seg_fp16.json").write_text(
        json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
    (out_dir / "SHA256SUMS").write_text(
        f"{meta['engine_sha256']}  r9_box_instance_seg_fp16.engine\n", encoding="utf-8")
    print(f"\n[完成] {out_dir}")
    print("  下一步（安装，注意 install 类脚本拒绝覆盖同名不同内容的文件）：")
    print("    mv models/b56/r9/r9_box_instance_seg_fp16.engine "
          "models/b56/r9/r9_box_instance_seg_fp16.engine.r9_prev.bak")
    print(f"    cp {engine_path} models/b56/r9/")
    print("    # 然后按需要重标 seg_confidence、锚定 sha256、复测 seg_gpu_ms")
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--inspect", nargs="+", default=[], help="只读检查一个或多个 .engine")
    ap.add_argument("--export", default="", help="从 .pt 导出 ONNX+engine 到 --out-dir")
    ap.add_argument("--out-dir", default="/tmp/b131_seg_export")
    ap.add_argument("--device", default="cpu", help="ONNX 导出设备（TensorRT 用本机 GPU）")
    a = ap.parse_args()
    rc = 0
    for p in a.inspect:
        rc |= 0 if inspect_engine(Path(p)) else 1
    if a.export:
        rc |= export(Path(a.export), Path(a.out_dir), a.device)
    if not a.inspect and not a.export:
        ap.print_help()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
