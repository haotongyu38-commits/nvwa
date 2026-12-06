#!/usr/bin/env python3
"""B123 geometry funnel for far range: authoritative ledger plus distance split.

Two sources, never mixed:

* `/br/diagnostics/b54_trace` row `b54/trace/geometry_audit` (T1 ledger) is the
  authoritative per-candidate accounting: one row per final geometry Seg index
  per completed acquisition, keyed by sequence + index.
* `/br/diagnostics/b53_task_preview` instance rows are throttled but carry the
  measured distance, so they are used only for the distance cross-tab.

Usage: b123_far_stats.py debug/b54/last_valid.jsonl.gz [...]
"""
import gzip
import json
import sys
from collections import Counter, defaultdict

TRACE = "/br/diagnostics/b54_trace"
PREVIEW = "/br/diagnostics/b53_task_preview"
CAD_ABSENT = ("--", "", "0", "0.0", "-1")


def records(path):
    with gzip.open(path, "rt", errors="replace") as f:
        for line in f:
            if "b54_trace" not in line and "b53_task_preview" not in line:
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            yield record


def num(text, default=None):
    try:
        value = float(text)
    except (TypeError, ValueError):
        return default
    return value if value == value else default


def bucket(distance):
    if distance is None:
        return "unknown"
    if distance < 1.5:
        return "<1.5m"
    if distance < 2.5:
        return "1.5-2.5m"
    return ">=2.5m"


def stats(values, places=2):
    if not values:
        return "n=0"
    values = sorted(values)
    pick = lambda p: values[min(len(values) - 1, int(p * len(values)))]
    fmt = f"{{:.{places}f}}"
    return (f"n={len(values)} p10={fmt.format(pick(.1))} p50={fmt.format(pick(.5))} "
            f"p90={fmt.format(pick(.9))} max={fmt.format(values[-1])}")


def main(paths):
    if not paths:
        print(__doc__, file=sys.stderr)
        return 2
    ledger = {}
    preview = {}
    frames = 0
    for path in paths:
        for record in records(path):
            topic = record.get("topic")
            rows = record.get("rows") or []
            if not rows:
                continue
            if topic == TRACE:
                geometry = next((dict(r.get("values", [])) for r in rows
                                 if r.get("name") == "b54/trace/geometry"), None)
                if geometry is None:
                    continue
                frames += 1
                sequence = geometry.get("sequence")
                for row in rows:
                    if row.get("name") != "b54/trace/geometry_audit":
                        continue
                    data = {k: v for k, v in row.get("values", [])}
                    key = (record.get("stamp_ns"), sequence, data.get("index"))
                    ledger.setdefault(key, data)
            elif topic == PREVIEW:
                head = {k: v for k, v in rows[0].get("values", [])}
                fx = 0.0
                for field in str(head.get("size_audit_intrinsics", "")).split():
                    if field.startswith("fx="):
                        fx = num(field[3:], 0.0) or 0.0
                for row in rows[1:]:
                    if not row.get("name", "").startswith("b53/instance/"):
                        continue
                    data = {k: v for k, v in row.get("values", [])}
                    key = (head.get("sequence"), row.get("name"))
                    preview.setdefault(key, (data, fx))
    reasons = Counter()
    by_reason = defaultdict(lambda: defaultdict(list))
    stages = Counter()
    for data in ledger.values():
        why = data.get("geom_fail_reason") or "?"
        reasons[why] += 1
        stages[data.get("geom_stage", "?")] += 1
        by_reason[why]["maxfrac"].append(num(data.get("geom_plane_max_fraction"), -1.0))
        hits, total = num(data.get("geom_plane_max_hits")), num(data.get("geom_plane_total_hits"))
        if hits and total:
            by_reason[why]["share"].append(hits / total)
        sampled = num(data.get("geom_mask_sampled"))
        if sampled:
            by_reason[why]["sampled"].append(sampled)
    total = sum(reasons.values())
    print(f"acquisitions={frames} ledger_candidates={total}")
    for why, count in reasons.most_common():
        print(f"  {why:16s} {count:5d}  {100.0 * count / max(1, total):5.1f}%")
    print("\nstage:", dict(stages.most_common(6)))
    print("\nper terminal reason (plane evidence, measured rows only):")
    for why, c in sorted(by_reason.items(), key=lambda kv: -len(kv[1]["maxfrac"])):
        if len(c["maxfrac"]) < 20:
            continue
        fractions = [v for v in c["maxfrac"] if v >= 0]
        print(f"  {why:16s} plane_max_fraction {stats(fractions)}")
        print(f"  {'':16s} max/total hits     {stats(c['share'])}")
        print(f"  {'':16s} mask_sampled       {stats(c['sampled'], 0)}")
    if preview:
        totals = defaultdict(Counter)
        dist_reasons = defaultdict(Counter)
        far_frac = defaultdict(list)
        wide = defaultdict(Counter)
        for data, fx in preview.values():
            z = num(data.get("size_audit_median_z_m"))
            b = bucket(z)
            totals[b]["n"] += 1
            edge = data.get("cad_edge_mm")
            if edge is not None and edge not in CAD_ABSENT:
                totals[b]["cad"] += 1
            if data.get("size_audit_clipped") == "true":
                totals[b]["clipped"] += 1
            why = data.get("geom_fail_reason")
            if why is None:
                why = "CAD" if edge is not None and edge not in CAD_ABSENT \
                    else data.get("far_mask_reason") or "?"
            dist_reasons[b][why] += 1
            box = data.get("bbox", "")
            if fx > 0.0 and z and len(box.split(",")) == 4:
                x0, _, x1, _ = [int(v) for v in box.split(",")]
                implied = (x1 - x0) / fx * z
                wide[why]["n"] += 1
                if implied > 0.45:
                    wide[why]["gt045"] += 1
                if implied > 0.80:
                    wide[why]["gt080"] += 1
            hits, mask = num(data.get("geom_far_n_plane")), num(data.get("geom_far_n_mask"))
            if hits is not None and mask:
                far_frac[b].append(hits / mask)
        print("\nterminal reason by measured distance (preview rows, deduplicated):")
        for b in ("<1.5m", "1.5-2.5m", ">=2.5m", "unknown"):
            s = totals[b]
            if not s["n"]:
                continue
            print(f"  {b:9s} instances={s['n']:5d}  CAD={s['cad']:5d} "
                  f"({100.0 * s['cad'] / s['n']:5.1f}%)  clipped={s['clipped']:4d}")
            print("            " + ", ".join(
                f"{k}={v}({100.0 * v / s['n']:.0f}%)"
                for k, v in dist_reasons[b].most_common(6)))
        for b, values in far_frac.items():
            if values:
                print(f"far plane hits / mask points {b}: {stats(values)}")
        print("\nimplied mask width from bbox and measured depth (>0.45 m is wider"
              " than any block, so the mask holds several):")
        for why, c in sorted(wide.items(), key=lambda kv: -kv[1]["n"]):
            if c["n"] < 20:
                continue
            print(f"  {why:16s} n={c['n']:4d}  >0.45m {100.0 * c['gt045'] / c['n']:5.1f}%"
                  f"  >0.80m {100.0 * c['gt080'] / c['n']:5.1f}%")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
