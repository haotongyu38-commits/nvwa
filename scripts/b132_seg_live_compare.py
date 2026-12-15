#!/usr/bin/env python3
"""多分割模型实时同屏对比 —— 一个窗口里左右并排，实时播放/实时相机。

画面布局：
    ┌──────────────────────┬──────────────────────┐
    │ 模型 A（左上角标注）  │ 模型 B               │
    │ 掩码半透明填充+框+置信│ 掩码半透明填充+框+置信│
    └──────────────────────┴──────────────────────┘
    底部状态条：帧号 / 每模型 延迟 ms 与检出数 / 总 FPS / 暂停与掩码开关

按键：
    q / ESC  退出        s  存一张对比图（--out 目录）
    space    暂停/继续    h  掩码显示开关      1..9  只留该模型（再按恢复）

数据源三种：
    --source cam:0          摄像头（或 cam:/dev/video6）
    --source /path/frames   B131 dump 帧目录（frame_*/rgb.bin + meta.txt）
    --source /path/imgdir   普通图片目录（jpg/png）

无窗口也能出片（给没有 DISPLAY 的机器）：
    --record out.mp4 --no-window

例：
    python scripts/b132_seg_live_compare.py \
        /home/yht/b54_model_backups/seg_v17_20261129_163529/best.pt \
        /data/workspace/nvwa/runs/yolo11_tower/seg/weights/best.pt \
        --source cam:0 --imgsz 640 --conf 0.25
"""
from __future__ import annotations

import argparse
import time
from collections import deque
from pathlib import Path

import numpy as np

CLASS_NAMES = {0: "red350", 1: "blue350", 2: "top200"}
COLORS = {0: (60, 60, 235), 1: (235, 90, 40), 2: (40, 220, 240)}
IMG_EXT = {".jpg", ".jpeg", ".png", ".bmp"}


# ------------------------------------------------------------- 数据源
def make_source(spec: str):
    """返回 iterator：每次 yield (frame_id, bgr_image)。循环播放到 Ctrl-C。"""
    import cv2

    if spec.startswith("cam:"):
        node = spec.split(":", 1)[1]
        cap = cv2.VideoCapture(int(node) if node.isdigit() else node)
        if not cap.isOpened():
            raise SystemExit(f"打不开摄像头 {node}（可能被别的进程占用，先 "
                             f"fuser -v {node if not node.isdigit() else '/dev/video'+node}）")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 848)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_FPS, 30)
        w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        print(f"[源] 摄像头 {node}  {w}x{h}")

        def gen():
            i = 0
            while True:
                ok, frame = cap.read()
                if not ok:
                    print("[源] 相机读帧失败，重试 0.2s")
                    time.sleep(0.2)
                    continue
                yield i, frame
                i += 1
        return gen()

    p = Path(spec)
    if not p.exists():
        raise SystemExit(f"源不存在: {p}")

    # B131 dump：frame_*/rgb.bin
    frames = sorted([d for d in p.iterdir() if d.is_dir() and (d / "rgb.bin").exists()])
    if frames:
        import sys
        sys.path.insert(0, str(Path(__file__).parent))
        from b132_seg_compare import read_meta, load_rgb
        print(f"[源] B131 dump {len(frames)} 帧：{p}")

        def gen():
            i = 0
            while True:
                for fr in frames:
                    meta = read_meta(fr / "meta.txt") if (fr / "meta.txt").exists() else {}
                    img = load_rgb(fr, meta)
                    if img is None:
                        continue
                    yield i, img
                    i += 1
        return gen()

    # 普通图片目录
    imgs = sorted([f for f in p.rglob("*") if f.suffix.lower() in IMG_EXT])
    if not imgs:
        raise SystemExit(f"{p} 下没有图片也没有 rgb.bin 帧")
    print(f"[源] 图片目录 {len(imgs)} 张")

    def gen():
        i = 0
        while True:
            for f in imgs:
                img = cv2.imread(str(f))
                if img is None:
                    continue
                yield i, img
                i += 1
    return gen()


# ------------------------------------------------------------- 推理与绘制
def infer(model, img, imgsz, conf, iou):
    t0 = time.perf_counter()
    r = model.predict(img, imgsz=imgsz, conf=conf, iou=iou, verbose=False,
                      retina_masks=True)[0]
    ms = (time.perf_counter() - t0) * 1000.0
    dets = []
    if r.boxes is not None and len(r.boxes):
        boxes = r.boxes.xyxy.cpu().numpy()
        cls = r.boxes.cls.cpu().numpy().astype(int)
        sc = r.boxes.conf.cpu().numpy()
        masks = r.masks.data.cpu().numpy() if r.masks is not None else None
        for i in range(len(boxes)):
            m = None
            if masks is not None and i < len(masks):
                mi = masks[i] > 0.5
                if mi.shape != img.shape[:2]:
                    import cv2
                    mi = cv2.resize(mi.astype(np.uint8), (img.shape[1], img.shape[0]),
                                    interpolation=cv2.INTER_NEAREST) > 0
                m = mi
            dets.append({"cls": int(cls[i]), "conf": float(sc[i]),
                         "bbox": boxes[i].tolist(), "mask": m})
    return dets, ms


def render(img, dets, name, ms, show_mask=True, scale=1.0):
    import cv2
    out = img.copy()
    if show_mask:
        layer = np.zeros_like(out)
        any_mask = False
        for d in dets:
            if d["mask"] is not None:
                layer[d["mask"]] = COLORS.get(d["cls"], (0, 255, 0))
                any_mask = True
        if any_mask:
            out = cv2.addWeighted(out, 1.0, layer, 0.45, 0)
    for d in dets:
        c = COLORS.get(d["cls"], (0, 255, 0))
        x1, y1, x2, y2 = [int(v) for v in d["bbox"]]
        cv2.rectangle(out, (x1, y1), (x2, y2), c, 2)
        cv2.putText(out, f"{CLASS_NAMES.get(d['cls'], d['cls'])} {d['conf']:.2f}",
                    (x1, max(14, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1,
                    cv2.LINE_AA)
    if scale != 1.0:
        out = cv2.resize(out, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    # 标题条
    bar = np.zeros((30, out.shape[1], 3), np.uint8)
    cnt = {}
    for d in dets:
        cnt[d["cls"]] = cnt.get(d["cls"], 0) + 1
    txt = (f"{name}   n={len(dets)}   " +
           " ".join(f"{CLASS_NAMES.get(k,k)}:{v}" for k, v in sorted(cnt.items())) +
           f"   {ms:.1f}ms")
    cv2.putText(bar, txt, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1,
                cv2.LINE_AA)
    return cv2.vconcat([bar, out])


def list_cameras() -> None:
    """列出所有 /dev/video* 的型号、index 与权限，并给出修复建议。"""
    import os
    import stat
    rows = []
    for n in range(16):
        dev = f"/dev/video{n}"
        sysd = f"/sys/class/video4linux/video{n}"
        if not os.path.exists(sysd):
            continue
        try:
            name = open(f"{sysd}/name").read().strip()
            idx = open(f"{sysd}/index").read().strip()
        except OSError:
            name, idx = "?", "?"
        try:
            st = os.stat(dev)
            perm = stat.filemode(st.st_mode)[-9:]
            import grp, pwd
            own = f"{pwd.getpwuid(st.st_uid).pw_name}:{grp.getgrgid(st.st_gid).gr_name}"
            readable = os.access(dev, os.R_OK)
        except OSError:
            perm, own, readable = "?", "?", False
        rows.append((dev, name, idx, perm, own, readable))
    if not rows:
        print("没有任何 /dev/video*（相机没插或驱动没起）")
        return
    print(f"{'节点':<14}{'型号':<40}{'index':<7}{'权限':<11}{'属主':<14}可读")
    bad = []
    for dev, name, idx, perm, own, readable in rows:
        print(f"{dev:<14}{name[:38]:<40}{idx:<7}{perm:<11}{own:<14}"
              f"{'是' if readable else '否 ←'}")
        if not readable:
            bad.append(dev)
    if bad:
        print("\n当前用户不可读的节点：" + " ".join(bad))
        print("修复（需要 sudo，输入密码后生效）：")
        print(f"  sudo chgrp video {' '.join(bad)}")
        print(f"  sudo chmod 660 {' '.join(bad)}")
        print("  # 持久化：/etc/udev/rules.d/99-realsense-uvc.rules 加")
        print('  #   SUBSYSTEM=="video4linux", ATTRS{idVendor}=="8086", '
              'MODE="0660", GROUP="video"')
        print("  sudo udevadm control --reload-rules && "
              "sudo udevadm trigger --subsystem-match=video4linux")
    else:
        print("\n全部可读，可以直接 --source cam:<节点>")


def main() -> int:
    ap = argparse.ArgumentParser(description="多分割模型实时同屏对比")
    ap.add_argument("models", nargs="*")
    ap.add_argument("--list-cameras", action="store_true",
                    help="只列出本机视频节点/权限，然后退出")
    ap.add_argument("--source", default="cam:0")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--iou", type=float, default=0.7)
    ap.add_argument("--scale", type=float, default=0.75, help="每路画面缩放（宽了看不清）")
    ap.add_argument("--record", default="", help="写成 mp4")
    ap.add_argument("--out", default="/tmp/b131_cmp", help="按 s 存图的目录")
    ap.add_argument("--no-window", action="store_true", help="不弹窗（只配合 --record）")
    ap.add_argument("--max-frames", type=int, default=0)
    a = ap.parse_args()

    if a.list_cameras:
        list_cameras()
        return 0

    import cv2
    from ultralytics import YOLO

    if not a.models:
        raise SystemExit("至少给一个模型路径（或 --list-cameras 自检）")
    models = []
    for p in a.models:
        mp = Path(p)
        if not mp.exists():
            raise SystemExit(f"模型不存在: {mp}")
        name = mp.parent.parent.name if mp.name == "best.pt" else mp.stem
        models.append({"name": name, "path": str(mp), "model": YOLO(str(mp))})
        print(f"[模型] {name:22s} {mp}  ({mp.stat().st_size/1e6:.1f} MB)")
    if len(models) == 1:
        print("[提示] 只给了一个模型，自己跟自己比没意义；至少给两个")

    outdir = Path(a.out)
    outdir.mkdir(parents=True, exist_ok=True)
    writer = None
    src = make_source(a.source)
    show_mask = True
    paused = False
    only = None
    fps_hist = deque(maxlen=30)
    n = 0
    last = None
    dets_cache = None

    print("[按键] q 退出 / s 存图 / space 暂停 / h 掩码 / 1..9 只看第N个模型")
    try:
        for fid, img in src:
            t0 = time.perf_counter()
            panels, per = [], []
            for mi, md in enumerate(models):
                if only is not None and mi != only:
                    continue
                dets, ms = infer(md["model"], img, a.imgsz, a.conf, a.iou)
                per.append(f"{md['name']}:{len(dets)}个/{ms:.0f}ms")
                panels.append(render(img, dets, md["name"], ms, show_mask, a.scale))
                if mi == 0:
                    dets_cache = dets
                    last = img
            if not panels:
                panels = [render(img, [], "none", 0.0, show_mask, a.scale)]
            view = cv2.hconcat(panels)
            # 底部状态条
            dt = time.perf_counter() - t0
            fps_hist.append(1.0 / max(dt, 1e-6))
            fps = float(np.mean(fps_hist))
            foot = np.zeros((26, view.shape[1], 3), np.uint8)
            cv2.putText(foot, f"#{fid}  " + "   ".join(per) + f"   全流程 {fps:.1f} FPS"
                        + ("   [暂停]" if paused else "") + ("   [无掩码]" if not show_mask else ""),
                        (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 255, 200), 1,
                        cv2.LINE_AA)
            view = cv2.vconcat([view, foot])

            if a.record:
                if writer is None:
                    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                    writer = cv2.VideoWriter(a.record, fourcc, 15.0,
                                             (view.shape[1], view.shape[0]))
                writer.write(view)

            if not a.no_window:
                cv2.imshow("B131 seg compare  (q quit / s save / space pause / h mask)",
                           view)
                k = cv2.waitKey(1) & 0xFF
                if k in (ord("q"), 27):
                    break
                if k == ord("s"):
                    f = outdir / f"cmp_{fid:06d}.jpg"
                    cv2.imwrite(str(f), view)
                    print(f"  存图 → {f}")
                elif k == ord(" "):
                    # 暂停：卡在同一帧直到再按空格
                    cv2.waitKey(0)
                elif k == ord("h"):
                    show_mask = not show_mask
                elif ord("1") <= k <= ord("9"):
                    idx = k - ord("1")
                    only = None if (only == idx or idx >= len(models)) else idx
            n += 1
            if a.max_frames and n >= a.max_frames:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if writer is not None:
            writer.release()
            print(f"[输出] {a.record}")
        if not a.no_window:
            cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
