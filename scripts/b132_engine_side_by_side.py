#!/usr/bin/env python3
"""两个分割引擎跑同一批帧，输出逐帧对照图 + 统计。

用途：换分割模型后，用同一批真实帧对比新旧引擎的实际输出（不是拿 ultralytics 去读
R9 引擎——那类引擎没有 ultralytics 元数据，YOLO() 解码会得到乱码）。

    ~/miniconda3/envs/yolo12/bin/python scripts/b132_engine_side_by_side.py \
        --a models/b56/r9/r9_box_instance_seg_fp16.engine.r9v17.bak \
        --b models/b56/r9/r9_box_instance_seg_fp16.engine \
        --frames ~/nvwa_b132_debug_*/frames --limit 8 \
        --out runs/engine_compare

输出：
    <out>/frame_XXXX.png   三联图：原图 | A 掩码 | B 掩码
    <out>/compare.csv      逐帧每类计数、平均置信、两者匹配数与 mask IoU
    <out>/summary.md       汇总
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

CLASS_NAMES = ("block350_red", "block350_blue", "top200")
COLORS = {0: (255, 64, 64), 1: (64, 128, 255), 2: (255, 255, 64)}
INPUT = 640
PAD = 114
NM = 32


# ---------------------------------------------------------------- engine
class Engine:
    def __init__(self, path: Path):
        import tensorrt as trt
        import torch

        self.torch = torch
        logger = trt.Logger(trt.Logger.ERROR)
        with path.open("rb") as f, trt.Runtime(logger) as rt:
            self.engine = rt.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f"反序列化失败: {path}")
        self.ctx = self.engine.create_execution_context()
        names = [self.engine.get_tensor_name(i) for i in range(self.engine.num_io_tensors)]
        self.shapes = {n: tuple(self.engine.get_tensor_shape(n)) for n in names}
        for need in ("images", "output0", "output1"):
            if need not in self.shapes:
                raise RuntimeError(f"{path}: 缺少张量 {need}（实际 {names}）")
        if self.shapes["images"] != (1, 3, INPUT, INPUT):
            raise RuntimeError(f"{path}: images 形状 {self.shapes['images']} 不是 (1,3,{INPUT},{INPUT})")
        self.bufs = {
            n: torch.empty(self.shapes[n], dtype=torch.float32, device="cuda") for n in names
        }
        for n in names:
            self.ctx.set_tensor_address(n, self.bufs[n].data_ptr())
        self.stream = torch.cuda.Stream()

    def infer(self, x: np.ndarray):
        torch = self.torch
        self.bufs["images"].copy_(torch.from_numpy(x).cuda())
        if not self.ctx.execute_async_v3(self.stream.cuda_stream):
            raise RuntimeError("execute_async_v3 失败")
        self.stream.synchronize()
        det = self.bufs["output0"].cpu().numpy()[0]
        proto = self.bufs["output1"].cpu().numpy()[0]
        return det, proto


# ---------------------------------------------------------------- decode
def letterbox(rgb: np.ndarray):
    import torch

    h, w = rgb.shape[:2]
    r = min(INPUT / h, INPUT / w)
    nw, nh = int(round(w * r)), int(round(h * r))
    t = torch.from_numpy(np.ascontiguousarray(rgb)).permute(2, 0, 1)[None].float()
    rs = torch.nn.functional.interpolate(t, size=(nh, nw), mode="bilinear", align_corners=False)
    canvas = np.full((INPUT, INPUT, 3), PAD, np.uint8)
    top, left = (INPUT - nh) // 2, (INPUT - nw) // 2
    canvas[top:top + nh, left:left + nw] = rs[0].permute(1, 2, 0).numpy().astype(np.uint8)
    return canvas, r, left, top


def decode(det: np.ndarray, proto: np.ndarray, conf_thr: float, iou_thr: float):
    """det: [39,8400] -> list of (cls, conf, xyxy at 640, mask at 640)。"""
    ncls = det.shape[0] - 4 - NM
    if ncls <= 0:
        raise RuntimeError(f"output0 行数 {det.shape[0]} 无法容纳 4+{NM}+类数")
    boxes = det[:4].T                      # cx,cy,w,h
    cls_raw = det[4:4 + ncls].T             # [8400, ncls]
    coeff = det[4 + ncls:4 + ncls + NM].T  # [8400, 32]

    prob = cls_raw if (cls_raw.min() >= -0.01 and cls_raw.max() <= 1.01) else \
        1.0 / (1.0 + np.exp(-cls_raw))
    ci = prob.argmax(axis=1)
    cf = prob[np.arange(len(prob)), ci]
    keep = cf > conf_thr
    if not keep.any():
        return []
    boxes, coeff, ci, cf = boxes[keep], coeff[keep], ci[keep], cf[keep]

    xyxy = np.empty_like(boxes)
    xyxy[:, 0] = boxes[:, 0] - boxes[:, 2] / 2
    xyxy[:, 1] = boxes[:, 1] - boxes[:, 3] / 2
    xyxy[:, 2] = boxes[:, 0] + boxes[:, 2] / 2
    xyxy[:, 3] = boxes[:, 1] + boxes[:, 3] / 2

    order = cf.argsort()[::-1]
    out = []
    taken = np.zeros(len(xyxy), bool)
    for i in order:
        if taken[i]:
            continue
        same = (ci == ci[i]) & ~taken
        iou = _iou(xyxy[i], xyxy[same])
        drop = np.zeros(len(xyxy), bool)
        drop[np.flatnonzero(same)] = iou > iou_thr
        taken |= drop
        m = 1.0 / (1.0 + np.exp(-(coeff[i] @ proto.reshape(NM, -1))))
        m = m.reshape(160, 160) > 0.5
        full = np.zeros((INPUT, INPUT), bool)          # 160 -> 640
        full[:160 * 4, :160 * 4] = np.repeat(np.repeat(m, 4, 0), 4, 1)
        x1, y1, x2, y2 = xyxy[i].astype(int)
        inside = np.zeros_like(full)
        inside[max(y1, 0):max(y2, 0), max(x1, 0):max(x2, 0)] = True
        out.append(dict(cls=int(ci[i]), conf=float(cf[i]), xyxy=xyxy[i].tolist(),
                        mask=full & inside))
    return out


def _iou(a, b):
    x1 = np.maximum(a[0], b[:, 0]); y1 = np.maximum(a[1], b[:, 1])
    x2 = np.minimum(a[2], b[:, 2]); y2 = np.minimum(a[3], b[:, 3])
    inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
    aa = (a[2] - a[0]) * (a[3] - a[1])
    bb = (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1])
    return inter / np.maximum(aa + bb - inter, 1e-9)


def match(a: list, b: list, mask_iou_thr: float = 0.3):
    """同类、mask IoU >= 阈值算匹配。"""
    used = set()
    pairs = []
    for i, da in enumerate(a):
        best, bi = 0.0, None
        for j, db in enumerate(b):
            if j in used or db["cls"] != da["cls"]:
                continue
            inter = np.logical_and(da["mask"], db["mask"]).sum()
            union = np.logical_or(da["mask"], db["mask"]).sum()
            v = inter / union if union else 0.0
            if v > best:
                best, bi = v, j
        if bi is not None and best >= mask_iou_thr:
            used.add(bi)
            pairs.append((i, bi, best))
    return pairs


# ---------------------------------------------------------------- main
def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", required=True, help="引擎 A（通常是旧引擎）")
    ap.add_argument("--b", required=True, help="引擎 B（通常是新引擎）")
    ap.add_argument("--frames", required=True, help="dump 帧目录（含 rgb.bin/meta.txt）")
    ap.add_argument("--limit", type=int, default=8)
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--iou", type=float, default=0.45)
    ap.add_argument("--out", default="runs/engine_compare")
    args = ap.parse_args()

    frames_root = Path(args.frames).expanduser()
    dirs = sorted([d for d in frames_root.iterdir() if (d / "rgb.bin").exists()])
    dirs = dirs[:: args.stride][: args.limit]
    if not dirs:
        print(f"没有可用帧: {frames_root}")
        return 2
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    from PIL import Image

    ea, eb = Engine(Path(args.a)), Engine(Path(args.b))
    print(f"A = {Path(args.a).name}\nB = {Path(args.b).name}\n帧数 {len(dirs)}")

    rows = []
    dets = []
    for d in dirs:
        w = h = None
        for line in (d / "meta.txt").read_text().splitlines():
            f = line.split()
            if f and f[0] == "rgb":
                w, h = int(f[1]), int(f[2]); break
        rgb = np.frombuffer((d / "rgb.bin").read_bytes(), np.uint8).reshape(h, w, 3)
        lb, r, left, top = letterbox(rgb)
        x = lb.astype(np.float32) / 255.0
        x = np.ascontiguousarray(x.transpose(2, 0, 1)[None])
        da_det, da_proto = ea.infer(x)
        db_det, db_proto = eb.infer(x)
        da = decode(da_det, da_proto, args.conf, args.iou)
        db = decode(db_det, db_proto, args.conf, args.iou)
        pairs = match(da, db)

        def counts(lst):
            c = [0, 0, 0]
            for o in lst:
                c[o["cls"]] += 1
            return c
        ca, cb = counts(da), counts(db)
        flips = {}
        for ia, ib, _iou_v in pairs:
            key = f"{CLASS_NAMES[da[ia]['cls']]}->{CLASS_NAMES[db[ib]['cls']]}"
            flips[key] = flips.get(key, 0) + 1
        row = dict(frame=d.name, flips=json.dumps(flips, ensure_ascii=False),
                   a_red=ca[0], a_blue=ca[1], a_top=ca[2], a_total=len(da),
                   b_red=cb[0], b_blue=cb[1], b_top=cb[2], b_total=len(db),
                   matched=len(pairs),
                   a_conf=round(float(np.mean([o["conf"] for o in da])), 3) if da else 0.0,
                   b_conf=round(float(np.mean([o["conf"] for o in db])), 3) if db else 0.0,
                   mask_iou=round(float(np.mean([p[2] for p in pairs])), 3) if pairs else 0.0)
        rows.append(row)
        for tag, lst in (("A", da), ("B", db)):
            for o in lst:
                x1, y1, x2, y2 = o["xyxy"]
                box_area = max(1.0, (x2 - x1) * (y2 - y1))
                dets.append(dict(frame=d.name, engine=tag, cls=CLASS_NAMES[o["cls"]],
                                 conf=round(o["conf"], 3),
                                 box_w=round(x2 - x1, 1), box_h=round(y2 - y1, 1),
                                 mask_area=int(o["mask"].sum()),
                                 fill=round(float(o["mask"].sum()) / box_area, 3)))
        print(f"{d.name}: A total={len(da)} {ca} | B total={len(db)} {cb} | 匹配 {len(pairs)}")

        # 三联图
        def overlay(lst, title):
            img = rgb.copy()
            for o in lst:
                m = o["mask"][top:top + int(round(h * r)), left:left + int(round(w * r))]
                m = np.array(Image.fromarray(m.astype(np.uint8) * 255).resize((w, h),
                                                                            Image.NEAREST)) > 127
                img[m] = (0.45 * img[m] + 0.55 * np.array(COLORS[o["cls"]])).astype(np.uint8)
                x1, y1, x2, y2 = [int(v) for v in o["xyxy"]]
                x1, y1 = max(0, (x1 - left) / r), max(0, (y1 - top) / r)
                x2, y2 = min(w - 1, (x2 - left) / r), min(h - 1, (y2 - top) / r)
                if x2 > x1 and y2 > y1:
                    img[int(y1):int(y1) + 2, int(x1):int(x2)] = COLORS[o["cls"]]
                    img[int(y2) - 2:int(y2), int(x1):int(x2)] = COLORS[o["cls"]]
                    img[int(y1):int(y2), int(x1):int(x1) + 2] = COLORS[o["cls"]]
                    img[int(y1):int(y2), int(x2) - 2:int(x2)] = COLORS[o["cls"]]
            return img, title
        tiles = [overlay(da, f"A {ca}"), overlay(db, f"B {cb}")]
        canvas = np.zeros((h, w * 3 + 16, 3), np.uint8)
        canvas[:, :w] = rgb
        canvas[:, w + 8:2 * w + 8] = tiles[0][0]
        canvas[:, 2 * w + 16:] = tiles[1][0]
        Image.fromarray(canvas).save(out / f"{d.name}.png")

    if dets:
        with (out / "detections.csv").open("w", newline="") as f:
            wr = csv.DictWriter(f, fieldnames=list(dets[0]))
            wr.writeheader(); wr.writerows(dets)
    with (out / "compare.csv").open("w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0]))
        wr.writeheader(); wr.writerows(rows)

    tot = {k: sum(r[k] for r in rows) for k in ("a_red", "a_blue", "a_top", "a_total",
                                                "b_red", "b_blue", "b_top", "b_total", "matched")}
    (out / "summary.json").write_text(json.dumps(rows, indent=2, ensure_ascii=False))
    md = ["# 引擎 A/B 同帧对比", "",
          f"- A = `{Path(args.a).name}`", f"- B = `{Path(args.b).name}`",
          f"- 帧数 {len(rows)}，conf {args.conf}，NMS IoU {args.iou}，匹配判据 mask IoU>=0.3", "",
          "| | red | blue | top200 | 合计 |", "|---|---|---|---|---|",
          f"| A | {tot['a_red']} | {tot['a_blue']} | {tot['a_top']} | {tot['a_total']} |",
          f"| B | {tot['b_red']} | {tot['b_blue']} | {tot['b_top']} | {tot['b_total']} |", "",
          f"逐帧匹配总数 {tot['matched']}；平均 mask IoU "
          f"{np.mean([r['mask_iou'] for r in rows if r['mask_iou']]):.3f}", ""]
    (out / "summary.md").write_text("\n".join(md) + "\n")
    print("\n".join(md))
    print(f"输出目录: {out.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
