#!/usr/bin/env python3
"""对比两个（或多个）分割模型在 B131 调试帧上的表现。

输入是 nvwa_b131 运行时 dump 的帧目录，每帧：
    rgb.bin     1280x720 rgb8   （meta 里 rgb <w> <h> <step> "rgb8"）
    depth.bin   1280x720 16UC1
    mask_N.bin  1280x720 uint8  （运行时记录的实例掩码，全分辨率）
    meta.txt    K/D/P、以及 "mask <i> <cls> <conf> <x1> <y1> <x2> <y2> <bytes>"

注意：这里有**三方**可比
    1) 每个模型自己跑出来的检测
    2) 模型之间的一致性（同帧同框）
    3) 与运行时记录的掩码对比（那是产线上真实模型当时给出的结果）

**没有真值，所以不输出 mAP/精度**，只输出：数量、置信度、互相一致率、与线上记录的吻合度。
要精度必须在有标注的数据上跑 val。

用法：
    python scripts/b132_seg_compare.py MODEL_A MODEL_B FRAMES_DIR --conf 0.25 --stride 5
    python scripts/b132_seg_compare.py A B FRAMES --imgsz 864 --out /tmp/cmp --max-frames 20
"""
from __future__ import annotations

import argparse
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

CLASS_NAMES = {0: "block350_red", 1: "block350_blue", 2: "top200"}
COLORS = {0: (60, 60, 235), 1: (235, 90, 40), 2: (40, 220, 240)}


# ----------------------------------------------------------------- 帧读取
def read_meta(path: Path) -> dict:
    m = {"masks": []}
    for line in path.read_text(errors="ignore").splitlines():
        p = line.split()
        if not p:
            continue
        if p[0] == "rgb" and len(p) >= 5:
            m["rgb"] = {"w": int(p[1]), "h": int(p[2]), "step": int(p[3]),
                        "enc": p[4].strip('"')}
        elif p[0] == "depth" and len(p) >= 5:
            m["depth"] = {"w": int(p[1]), "h": int(p[2]), "step": int(p[3]),
                          "enc": p[4].strip('"')}
        elif p[0] == "K" and len(p) >= 10:
            m["K"] = np.array([float(x) for x in p[1:10]]).reshape(3, 3)
        elif p[0] == "mask" and len(p) >= 8:
            m["masks"].append({"idx": int(p[1]), "cls": int(p[2]), "conf": float(p[3]),
                               "bbox": [float(x) for x in p[4:8]]})
    return m


def load_rgb(frame: Path, meta: dict) -> np.ndarray | None:
    f = frame / "rgb.bin"
    if not f.exists():
        return None
    d = meta.get("rgb") or {}
    w, h, step = d.get("w", 1280), d.get("h", 720), d.get("step", 3840)
    raw = np.frombuffer(f.read_bytes(), np.uint8)
    rows = raw[: step * h].reshape(h, step)
    img = rows[:, : w * 3].reshape(h, w, 3)
    if d.get("enc", "rgb8") == "rgb8":          # 字节顺序是 RGB，转成 OpenCV 的 BGR
        img = img[..., ::-1]
    return np.ascontiguousarray(img)


def load_recorded_masks(frame: Path, meta: dict, shape) -> list[dict]:
    out = []
    for m in meta.get("masks", []):
        f = frame / f"mask_{m['idx']}.bin"
        if not f.exists():
            continue
        a = np.frombuffer(f.read_bytes(), np.uint8)
        if a.size != shape[0] * shape[1]:
            continue
        out.append({**m, "mask": (a.reshape(shape) > 127)})
    return out


# ----------------------------------------------------------------- 推理
def predict(model, img, imgsz, conf, iou):
    r = model.predict(img, imgsz=imgsz, conf=conf, iou=iou, verbose=False,
                      retina_masks=True)[0]
    dets = []
    if r.boxes is None or not len(r.boxes):
        return dets
    boxes = r.boxes.xyxy.cpu().numpy()
    cls = r.boxes.cls.cpu().numpy().astype(int)
    sc = r.boxes.conf.cpu().numpy()
    masks = r.masks.data.cpu().numpy() if r.masks is not None else None
    for i in range(len(boxes)):
        m = None
        if masks is not None and i < len(masks):
            m = masks[i] > 0.5
            if m.shape != img.shape[:2]:
                import cv2
                m = cv2.resize(m.astype(np.uint8), (img.shape[1], img.shape[0]),
                               interpolation=cv2.INTER_NEAREST) > 0
        dets.append({"cls": int(cls[i]), "conf": float(sc[i]),
                     "bbox": boxes[i].tolist(), "mask": m})
    return dets


def bbox_iou(a, b):
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    ua = (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inter
    return inter / ua if ua > 0 else 0.0


def mask_iou(ma, mb):
    if ma is None or mb is None:
        return None
    inter = np.logical_and(ma, mb).sum()
    uni = np.logical_or(ma, mb).sum()
    return float(inter / uni) if uni else None


def match(A, B, thr=0.5):
    """按 IoU 贪心匹配，返回 (pairs, onlyA, onlyB)。"""
    pairs, used = [], set()
    for i, a in enumerate(A):
        best, bj = thr, -1
        for j, b in enumerate(B):
            if j in used:
                continue
            v = bbox_iou(a["bbox"], b["bbox"])
            if v >= best:
                best, bj = v, j
        if bj >= 0:
            used.add(bj)
            pairs.append((i, bj, best))
    onlyA = [i for i in range(len(A)) if i not in {p[0] for p in pairs}]
    onlyB = [j for j in range(len(B)) if j not in used]
    return pairs, onlyA, onlyB


# ----------------------------------------------------------------- 画图
def draw(img, dets, recorded=None, tag=""):
    import cv2
    out = img.copy()
    for d in dets:
        if d.get("mask") is not None:
            layer = np.zeros_like(out)
            layer[d["mask"]] = COLORS.get(d["cls"], (0, 255, 0))
            out = cv2.addWeighted(out, 1.0, layer, 0.45, 0)
        x1, y1, x2, y2 = [int(v) for v in d["bbox"]]
        cv2.rectangle(out, (x1, y1), (x2, y2), COLORS.get(d["cls"], (0, 255, 0)), 2)
        cv2.putText(out, f"{CLASS_NAMES.get(d['cls'], d['cls'])[:11]} {d['conf']:.2f}",
                    (x1, max(12, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    COLORS.get(d["cls"], (0, 255, 0)), 1)
    for m in (recorded or []):
        cnts, _ = cv2.findContours(m["mask"].astype(np.uint8), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(out, cnts, -1, (255, 255, 255), 1)
    cv2.putText(out, tag, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)
    return out


# ----------------------------------------------------------------- 主流程
def main() -> int:
    ap = argparse.ArgumentParser(description="B131 调试帧上的分割模型对比（无真值，仅一致性）")
    ap.add_argument("models", nargs="+", help="一个或多个 .pt")
    ap.add_argument("frames", help="帧目录（内含 frame_*/rgb.bin）")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--iou", type=float, default=0.7)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--stride", type=int, default=1, help="每隔 N 帧取一帧")
    ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--match-iou", type=float, default=0.5)
    ap.add_argument("--out", default="", help="报告与对比图输出目录")
    ap.add_argument("--save-frames", action="store_true", help="输出左右对比图")
    a = ap.parse_args()

    from ultralytics import YOLO

    root = Path(a.frames)
    if not root.exists():
        raise SystemExit(f"帧目录不存在: {root}")
    frames = sorted([p for p in root.iterdir()
                     if p.is_dir() and (p / "rgb.bin").exists()])
    frames = frames[:: max(1, a.stride)]
    if a.max_frames:
        frames = frames[: a.max_frames]
    if not frames:
        raise SystemExit(f"{root} 下没找到含 rgb.bin 的帧")
    print(f"帧数 {len(frames)}（stride={a.stride}，源目录共 "
          f"{len([p for p in root.iterdir() if p.is_dir()])} 帧）")

    models = []
    for p in a.models:
        mp = Path(p)
        if not mp.exists():
            raise SystemExit(f"模型不存在: {mp}")
        m = YOLO(str(mp))
        if m.task != "segment":
            print(f"[警告] {mp.name} 的 task={m.task}，不是 segment")
        models.append({"name": mp.stem if mp.stem != "best" else mp.parent.parent.name
                       or mp.stem, "path": str(mp), "model": m})
        print(f"[模型] {models[-1]['name']:24s} {mp}  ({mp.stat().st_size/1e6:.1f} MB)")

    counts = [{c: 0 for c in CLASS_NAMES} for _ in models]
    confs = [[] for _ in models]
    n_frames_used = 0
    agree = defaultdict(list)          # 模型对之间：匹配率、IoU
    agree_cls = defaultdict(Counter)   # 类别翻转计数
    vs_rec = defaultdict(list)         # 与线上记录的一致性
    outdir = Path(a.out) if a.out else None
    if outdir:
        outdir.mkdir(parents=True, exist_ok=True)

    for fi, frame in enumerate(frames):
        meta = read_meta(frame / "meta.txt") if (frame / "meta.txt").exists() else {}
        img = load_rgb(frame, meta)
        if img is None:
            continue
        n_frames_used += 1
        h, w = img.shape[:2]
        rec = load_recorded_masks(frame, meta, (h, w))
        dets = []
        for mi, md in enumerate(models):
            d = predict(md["model"], img, a.imgsz, a.conf, a.iou)
            dets.append(d)
            for x in d:
                if x["cls"] in counts[mi]:
                    counts[mi][x["cls"]] += 1
                confs[mi].append(x["conf"])

        # 模型两两一致性
        for i in range(len(models)):
            for j in range(i + 1, len(models)):
                pairs, onlyA, onlyB = match(dets[i], dets[j], a.match_iou)
                key = (models[i]["name"], models[j]["name"])
                agree[key].append({
                    "frame": frame.name, "nA": len(dets[i]), "nB": len(dets[j]),
                    "matched": len(pairs), "onlyA": len(onlyA), "onlyB": len(onlyB),
                    "mean_iou": float(np.mean([p[2] for p in pairs])) if pairs else None,
                    "mean_miou": float(np.mean([v for v in
                                                (mask_iou(dets[i][p[0]]["mask"],
                                                          dets[j][p[1]]["mask"])
                                                 for p in pairs) if v is not None]))
                    if pairs else None,
                })
                for p in pairs:
                    ca, cb = dets[i][p[0]]["cls"], dets[j][p[1]]["cls"]
                    if ca != cb:
                        agree_cls[key][f"{CLASS_NAMES.get(ca)}→{CLASS_NAMES.get(cb)}"] += 1

        # 与线上记录（runtime 当时那套模型）对比
        if rec:
            for mi, md in enumerate(models):
                rec_pairs, _, _ = match(dets[mi], rec, a.match_iou)
                vs_rec[(models[mi]["name"], "recorded")].append(
                    {"n_det": len(dets[mi]), "n_rec": len(rec), "matched": len(rec_pairs)})

        if outdir and a.save_frames and len(dets) >= 2:
            import cv2
            left = draw(img, dets[0], rec, f"{models[0]['name']}")
            right = draw(img, dets[1], rec, f"{models[1]['name']}")
            cv2.imwrite(str(outdir / f"{frame.name}_cmp.jpg"),
                        cv2.hconcat([left, right]))

    # ------------------------------- 汇总
    lines = []
    P = lines.append
    P(f"# B131 调试帧分割模型对比\n")
    P(f"- 帧目录：`{root}`")
    P(f"- 使用帧数：**{n_frames_used}**（stride={a.stride}）")
    P(f"- 推理参数：imgsz={a.imgsz} conf={a.conf} iou={a.iou} 匹配阈值 IoU≥{a.match_iou}")
    P(f"- **无真值**：以下全部是一致性/数量统计，不是精度指标\n")
    P("## 1. 每个模型检出数量")
    P("| 模型 | 帧数 | " + " | ".join(CLASS_NAMES.values()) + " | 合计 | 平均置信 |")
    P("|---|---|" + "---|" * (len(CLASS_NAMES) + 2))
    for mi, md in enumerate(models):
        tot = sum(counts[mi].values())
        mc = np.mean(confs[mi]) if confs[mi] else float("nan")
        P(f"| `{md['name']}` | {n_frames_used} | "
          + " | ".join(str(counts[mi][c]) for c in CLASS_NAMES)
          + f" | {tot} | {mc:.3f} |")
    P("")
    if agree:
        P("## 2. 模型间一致性（同一帧同一目标是否都检出）")
        P("| 模型对 | 帧 | A检出 | B检出 | 匹配 | 仅A | 仅B | 匹配率 | bbox IoU | mask IoU |")
        P("|---|---|---|---|---|---|---|---|---|---|")
        for key, rows in agree.items():
            nA = sum(r["nA"] for r in rows)
            nB = sum(r["nB"] for r in rows)
            mm = sum(r["matched"] for r in rows)
            oA = sum(r["onlyA"] for r in rows)
            oB = sum(r["onlyB"] for r in rows)
            base = max(nA, nB, 1)
            ious = [r["mean_iou"] for r in rows if r["mean_iou"] is not None]
            mious = [r["mean_miou"] for r in rows if r["mean_miou"] is not None]
            iou_s = f"{np.mean(ious):.3f}" if ious else "-"
            P(f"| `{key[0]}` vs `{key[1]}` | {len(rows)} | {nA} | {nB} | {mm} | {oA} | {oB} "
              f"| {100*mm/base:.1f}% | {iou_s} |")
            if mious:
                P(f"\n  - mask IoU 均值 {np.mean(mious):.3f}")
        P("")
        P("### 类别翻转（同一目标被判成不同类）")
        for key, c in agree_cls.items():
            P(f"- `{key[0]}` vs `{key[1]}`：{dict(c) if c else '无'}")
        P("")
    if vs_rec:
        P("## 3. 与运行时记录掩码的吻合（线上那套模型当时给出的框）")
        P("| 模型 | 帧 | 检出 | 记录 | 对上 | 对不上 |")
        P("|---|---|---|---|---|---|")
        for (name, _), rows in vs_rec.items():
            P(f"| `{name}` | {len(rows)} | {sum(r['n_det'] for r in rows)} "
              f"| {sum(r['n_rec'] for r in rows)} | {sum(r['matched'] for r in rows)} "
              f"| {sum(r['n_rec']-r['matched'] for r in rows)} |")
        P("")
    report = "\n".join(lines)
    print()
    print(report)
    if outdir:
        (outdir / "report.md").write_text(report, encoding="utf-8")
        (outdir / "report.json").write_text(json.dumps({
            "models": [{"name": m["name"], "path": m["path"]} for m in models],
            "frames": n_frames_used, "imgsz": a.imgsz, "conf": a.conf,
            "counts": [counts[i] for i in range(len(models))],
            "agreement": {f"{k[0]} vs {k[1]}": v for k, v in agree.items()},
            "vs_recorded": {k[0]: v for k, v in vs_rec.items()},
        }, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
        print(f"\n报告 → {outdir/'report.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
