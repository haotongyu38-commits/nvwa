#!/usr/bin/env python3
"""B123 far-range geometry funnel from a recorded capture session.

Reports, per measured distance bucket: how many instances produced a CAD, and
why the far-range fallback (previewFarMaskCube) did not. Reads the same
b53_task_preview rows as scripts/b123_track_birth_stats.py; no images needed.

Usage: b123_far_stats.py debug/b54/last_valid.jsonl.gz [...]
"""
import gzip
import json
import sys
from collections import Counter, defaultdict

PREVIEW = "/br/diagnostics/b53_task_preview"
CAD_ABSENT = ("--", "", "0", "0.0", "-1")


def frames(path):
    with gzip.open(path, "rt", errors="replace") as f:
        for line in f:
            if "b53_task_preview" not in line:
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            if record.get("topic") != PREVIEW:
                continue
            rows = record.get("rows") or []
            if not rows:
                continue
            head = {k: v for k, v in rows[0].get("values", [])}
            yield head, rows[1:]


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


def main(paths):
    if not paths:
        print(__doc__, file=sys.stderr)
        return 2
    totals = defaultdict(Counter)
    far_reason = Counter()
    far_inlier = defaultdict(list)
    face_gate = Counter()
    frames_n = 0
    attempted = measured = skipped = 0
    far_attempts = far_recovered = 0
    for path in paths:
        for head, rows in frames(path):
            frames_n += 1
            for key, target in (("geometry_attempted", "attempted"),
                                ("geometry_measured", "measured"),
                                ("geometry_budget_skipped", "skipped"),
                                ("far_mask_attempts", "far_attempts"),
                                ("far_mask_recovered", "far_recovered")):
                value = int(num(head.get(key, "0"), 0))
                if target == "attempted":
                    attempted += value
                elif target == "measured":
                    measured += value
                elif target == "skipped":
                    skipped += value
                elif target == "far_attempts":
                    far_attempts += value
                else:
                    far_recovered += value
            for row in rows:
                if not row.get("name", "").startswith("b53/instance/"):
                    continue
                data = {k: v for k, v in row.get("values", [])}
                distance = num(data.get("size_audit_median_z_m"))
                b = bucket(distance)
                stats = totals[b]
                stats["n"] += 1
                edge = data.get("cad_edge_mm")
                if edge is not None and edge not in CAD_ABSENT:
                    stats["cad"] += 1
                if data.get("size_audit_clipped") == "true":
                    stats["clipped"] += 1
                reason = data.get("far_mask_reason", "")
                if reason:
                    far_reason[reason] += 1
                    if reason == "NOT_DOMINANT":
                        value = num(data.get("far_mask_inlier_fraction"))
                        if value is not None:
                            far_inlier[b].append(value)
                face_gate[data.get("front_face_gate", "?")] += 1
    print(f"frames={frames_n} geometry attempted={attempted} measured={measured} "
          f"budget_skipped={skipped}")
    print(f"far_mask attempts={far_attempts} recovered={far_recovered}")
    print("\nby measured distance (unknown = no depth sample, so no geometry row):")
    for b in ("<1.5m", "1.5-2.5m", ">=2.5m", "unknown"):
        s = totals[b]
        if not s["n"]:
            continue
        print(f"  {b:9s} instances={s['n']:5d}  CAD={s['cad']:5d} "
              f"({100.0 * s['cad'] / s['n']:5.1f}%)  clipped={s['clipped']:4d}")
    print("\nfar_mask_reason:", dict(far_reason.most_common(8)))
    print("front_face_gate:", dict(face_gate.most_common(6)))
    for b, values in far_inlier.items():
        if not values:
            continue
        values.sort()
        pick = lambda p: values[min(len(values) - 1, int(p * len(values)))]
        print(f"inlier_fraction {b}: n={len(values)} p50={pick(.5):.2f} "
              f"p90={pick(.9):.2f} max={values[-1]:.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
