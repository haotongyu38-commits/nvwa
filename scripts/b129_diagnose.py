#!/usr/bin/env python3
"""One-shot verdict: where do the blocks die, and is it the model or the pipeline.

Reads a B129_TRACE log and answers, without a human looking at the window:
  1. the funnel from detection to CAD
  2. for every block with no box, which stage removed it
  3. for a zero-mask block, whether the model returned an empty mask or the
     pipeline lost a mask the model did produce
  4. whether the box detector emitted detections the seg stage never saw
"""
import collections
import json
import statistics
import sys


def load(path):
    rows = []
    with open(path, "r", errors="replace") as fh:
        for line in fh:
            line = line.strip()
            if line:
                try:
                    rows.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    return rows


def pct(n, d):
    return f"{100.0 * n / d:5.1f}%" if d else "   -- "


def main(path):
    rows = load(path)
    if not rows:
        print("empty trace: did you set B129_TRACE and re-run?")
        return 1

    frames = len({r["seq"] for r in rows})
    cad = [r for r in rows if r["cad"]]
    bad = [r for r in rows if not r["cad"]]
    print(f"frames {frames} | block-frames {len(rows)} | CAD {len(cad)} "
          f"({pct(len(cad), len(rows)).strip()})")
    print()

    print("1. FUNNEL")
    print(f"   detected block-frames      {len(rows):6d}")
    print(f"   -> no mask at all          {sum(1 for r in bad if not (r.get('mask_pts') or 0)):6d}")
    print(f"   -> mask but rejected       {sum(1 for r in bad if (r.get('mask_pts') or 0)):6d}")
    print(f"   -> CAD                     {len(cad):6d}")
    print()

    print("2. WHY NO BOX")
    for (reason, far), n in collections.Counter(
            (r["cad_reason"] or "?", r["far"] or "-") for r in bad).most_common(10):
        print(f"   {n:6d}  {pct(n, max(1, len(bad)))}  {reason}  far={far}")
    print()

    zero = [r for r in bad if not (r.get("mask_pts") or 0)]
    print("3. ZERO-MASK VERDICT")
    if zero and "mask_area" in zero[0]:
        model = [r for r in zero if not (r.get("mask_area") or 0)]
        plumbing = [r for r in zero if (r.get("mask_area") or 0)]
        print(f"   {len(model):6d}  {pct(len(model), len(zero))}  model returned an EMPTY mask")
        print(f"   {len(plumbing):6d}  {pct(len(plumbing), len(zero))}  model produced pixels, PIPELINE lost them")
        if plumbing:
            a = sorted(r["mask_area"] for r in plumbing)
            print(f"           median mask area the pipeline dropped: {a[len(a) // 2]} px")
        if model:
            print()
            print("   profile of the model-empty blocks:")
            for key, label in (("cls", "class"), ("source", "source")):
                d = collections.Counter(r.get(key) for r in model)
                print(f"     {label:7s} {dict(d)}")
            h = statistics.median(r["box"][3] - r["box"][1] for r in model)
            hok = statistics.median(r["box"][3] - r["box"][1] for r in cad) if cad else 0
            print(f"     box height median {h:.0f} px  (blocks that worked: {hok:.0f} px)")
            print(f"     score median {statistics.median(r['score'] for r in model):.3f}")
    else:
        print("   (rerun with the current build: this trace predates mask_area)")
    print()

    print("4. DETECTOR VS SEG")
    seen = [r for r in rows if "segn" in r]
    if seen:
        dropped = sum(1 for r in seen if (r.get("posen") or 0) > (r.get("segn") or 0))
        print(f"   frames where boxes > seg instances: {dropped}/{frames}")
        ns = statistics.median(r.get("segn") or 0 for r in seen)
        npo = statistics.median(r.get("posen") or 0 for r in seen)
        print(f"   median seg instances {ns:.0f} | median pose boxes {npo:.0f}")
        if dropped > frames * 0.5:
            print("   -> the seg stage sees fewer instances than the box detector emits")
        else:
            print("   -> the seg stage does see every box; the masks themselves are empty")
    else:
        print("   (rerun with the current build)")
    print()

    print("5. IDENTITY")
    ids = {r.get("track") for r in rows if r.get("track")}
    print(f"   distinct b129 ids {len(ids)} | coasted block-frames "
          f"{sum(1 for r in rows if r.get('coast'))}")
    print()

    print("VERDICT")
    if zero and "mask_area" in zero[0]:
        model = [r for r in zero if not (r.get("mask_area") or 0)]
        plumbing = [r for r in zero if (r.get("mask_area") or 0)]
        if len(plumbing) > len(model):
            print("   The segmentation model is probably FINE. The pipeline is")
            print("   dropping masks it already produced. Fix the plumbing first.")
        elif len(model) > len(plumbing) * 3:
            print("   The segmentation model is returning empty masks for these")
            print("   blocks. That is a model problem, and the profile above says")
            print("   which classes and sizes to target.")
        else:
            print("   Mixed: both a model failure and a plumbing loss are present.")
            print("   Fix the plumbing half first, it is cheaper and measurable.")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "/tmp/b129_trace.jsonl"))
