#!/usr/bin/env python3
"""Turn a B129_TRACE log into 'where did this block die'.

The trace has one JSON line per block per frame. This reports, in order of
loss, which stage removed the block, so the answer to 'why is there no box
there' is a number rather than a guess.
"""
import collections
import json
import sys


def load(path):
    rows = []
    with open(path, "r", errors="replace") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return rows


def distance_of(row):
    # No depth in the trace; the box height is a usable proxy for range
    # ordering only, so buckets are reported by box size, not metres.
    return row["box"][3] - row["box"][1]


def main(path):
    rows = load(path)
    if not rows:
        print("empty trace")
        return 1
    frames = len({r["seq"] for r in rows})
    cad = sum(1 for r in rows if r["cad"])
    print(f"trace: {len(rows)} block-frames over {frames} frames, "
          f"CAD {cad} ({100.0 * cad / len(rows):.1f}%)")
    print()

    print("== why a block has no box (CAD false) ==")
    loss = collections.Counter(
        (r["cad_reason"] or "UNKNOWN", r["far"] or "-")
        for r in rows if not r["cad"]
    )
    for (reason, far), n in loss.most_common(14):
        print(f"  {n:6d}  {100.0 * n / max(1, len(rows) - cad):5.1f}%  "
              f"{reason:22s} far={far}")

    print()
    print("== first stage that rejected it ==")
    stage = collections.Counter(
        (r["stage"] or "NONE", r["reason"] or "NONE")
        for r in rows if not r["cad"]
    )
    for (st, reason), n in stage.most_common(12):
        print(f"  {n:6d}  {st:18s} {reason}")

    print()
    print("== zero-point cause: empty mask vs no depth ==")
    zero = [r for r in rows if not r["cad"] and not (r.get("mask_pts") or 0)]
    if zero and "maskpx" in zero[0]:
        empty = sum(1 for r in zero if not (r.get("maskpx") or 0))
        nod = len(zero) - empty
        print(f"  {empty:6d}  mask itself empty (segmentation produced nothing)")
        print(f"  {nod:6d}  mask has pixels but no valid depth behind them")
        if empty:
            med = sorted(r.get("maskpx") or 0 for r in zero if (r.get("maskpx") or 0))
            if med:
                print(f"  median mask pixels when present: {med[len(med) // 2]}")
    else:
        print("  (rerun with the current build to split this)")

    print()
    print("== mask support at the point of failure ==")
    buckets = collections.Counter()
    for r in rows:
        if r["cad"]:
            continue
        p = r.get("mask_pts") or 0
        buckets["0 points" if p == 0 else "1-19" if p < 20
                else "20-99" if p < 100 else "100+"] += 1
    for k in ("0 points", "1-19", "20-99", "100+"):
        if k in buckets:
            print(f"  {buckets[k]:6d}  {k}")

    print()
    print("== identity ==")
    ids = {r["track"] for r in rows if r.get("track")}
    coasted = sum(1 for r in rows if r.get("coast"))
    states = collections.Counter(r.get("tstate") or "?" for r in rows)
    print(f"  distinct b129 track ids {len(ids)}")
    print(f"  coasted block-frames {coasted}")
    print(f"  states {dict(states)}")

    # Identity churn: a box that stays put but changes id is the visible jump.
    print()
    print("== id changes on a stationary box ==")
    prev = {}
    jumps = 0
    for r in sorted(rows, key=lambda x: (x["seq"], x["si"])):
        key = r["si"]
        old = prev.get(key)
        if old and r.get("track") and old != r["track"] and r["cad"]:
            jumps += 1
        prev[key] = r.get("track")
    print(f"  id changes on a persistent slot: {jumps}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "/tmp/b129_trace.jsonl"))
