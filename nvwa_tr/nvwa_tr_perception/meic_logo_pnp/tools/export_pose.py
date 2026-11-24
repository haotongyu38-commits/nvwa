#!/usr/bin/env python3
"""Only in YOLO/conda shell. Runtime C++ never imports Python/Ultralytics."""
import argparse
from pathlib import Path

def main():
    p = argparse.ArgumentParser(description="Export single-class 9-keypoint YOLO11 Pose, raw FP32 I/O")
    p.add_argument("weights", type=Path)
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--opset", type=int, default=12)
    args = p.parse_args()
    if not args.weights.is_file():
        p.error(f"Weights not found: {args.weights}")
    if args.imgsz <= 0 or args.imgsz % 32:
        p.error("imgsz must be a positive multiple of 32")
    from ultralytics import YOLO
    model = YOLO(str(args.weights))
    if model.task != "pose" or list(model.model.model[-1].kpt_shape) != [9, 3] or len(model.names) != 1:
        p.error("Expected Pose model with kpt_shape=[9,3], nc=1; not detection weights")
    result = model.export(format="onnx", imgsz=args.imgsz, opset=args.opset,
                          batch=1, dynamic=False, half=False, simplify=True, nms=False)
    import onnxruntime as ort
    session = ort.InferenceSession(str(result), providers=["CPUExecutionProvider"])
    ins, outs = session.get_inputs(), session.get_outputs()
    if len(ins) != 1 or len(outs) != 1:
        raise RuntimeError("Expected one raw input and one raw output")
    shape = outs[0].shape
    if ins[0].shape != [1, 3, args.imgsz, args.imgsz] or len(shape) != 3 or shape[0] != 1 or 32 not in shape[1:]:
        raise RuntimeError(f"Unexpected model I/O: {ins[0].shape} -> {shape}")
    if ins[0].type != "tensor(float)" or outs[0].type != "tensor(float)":
        raise RuntimeError("Expected FP32 I/O")
    print(f"ONNX: {result}; input={ins[0].shape}; output={shape}")
    print("TensorRT 10 (on target GPU): trtexec --onnx=best.onnx --saveEngine=best.engine --fp16")
    print("Use engine with FP32 input/output and nms=False; do not copy engines across incompatible GPU/TRT versions.")
if __name__ == "__main__":
    main()
