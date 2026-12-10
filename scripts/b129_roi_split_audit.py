#!/usr/bin/env python3
"""Summarize B0 preview output without counting duplicated diagnostic rows."""
import collections
import gzip
import json
import pathlib
import sys

def main():
    if len(sys.argv) != 2:
        sys.exit("usage: python3 scripts/b129_roi_split_audit.py RUN_DIR")
    root = pathlib.Path(sys.argv[1])
    counts = collections.Counter()
    details = collections.Counter()
    errors = []
    by_distance = collections.Counter()
    with gzip.open(root / "geometry.jsonl.gz", "rt") as stream:
        for line in stream:
            frame = json.loads(line)
            counts["frames"] += 1
            v = frame["status"][0]["values"]
            enabled = v.get("b129_roi_split_enabled") == "true"
            counts["enabled_frames"] += int(enabled)
            counts["authorized_frames"] += int(v.get("execution_authorized") == "true")
            names = ("eligible", "attempts", "queued", "retained", "duplicate")
            n = {k: int(v.get("b129_roi_"+k, 0)) for k in names}
            counts.update(n)
            rows = [s for s in frame["status"][1:] if s["name"].startswith("b53/instance/")]
            cells = [s for s in frame["status"][1:] if s["values"].get("b129_roi_display_source") == "B129_ROI_SPLIT"]
            retained = [s for s in cells if s["name"].startswith("b54/inferred_display/")]
            duplicate = [s for s in cells if s["name"].startswith("b54/roi_duplicate/")]
            if n["attempts"] > 1 or n["attempts"] > n["eligible"] or n["queued"] > 4*n["attempts"]:
                errors.append([frame["frame_id"], "attempt or cell bound", n])
            if n["queued"] != n["retained"] + n["duplicate"] or len(retained) != n["retained"] or len(duplicate) != n["duplicate"]:
                errors.append([frame["frame_id"], "queue closure", n, len(retained), len(duplicate)])
            counts["ordinary_rows"] += len(rows)
            counts["ordinary_cad"] += sum(s["values"].get("geom_cad_available") == "true" for s in rows)
            for s in rows:
                x = s["values"]
                if "b129_roi_components" not in x:
                    continue
                details["audited_rows"] += 1
                for k in ("components", "large_components", "plane_patches", "local_fits", "proposed",
                          "conflict_rejected", "projection_rejected", "overlap_rejected", "budget_stopped", "cells"):
                    details[k] += int(x.get("b129_roi_"+k, 0))
            for s in retained:
                x = s["values"]
                if x.get("geometry_use") != "DISPLAY_ONLY" or x.get("top_candidate") == "true" or x.get("physical_top") == "true":
                    errors.append([frame["frame_id"], "non-display evidence", s["name"]])
                z = float(x.get("size_audit_median_z_m", 0.))
                key = "1.5-2" if 1.5 <= z < 2 else "2-2.5" if 2 <= z < 2.5 else "2.5-3" if 2.5 <= z < 3 else "other"
                by_distance[key] += 1
    if counts["frames"] != 176:
        errors.append(["unexpected benchmark frame count", counts["frames"]])
    if not counts["enabled_frames"] or counts["authorized_frames"]:
        errors.append(["enable or authorization mismatch"])
    out = {"pass": not errors, "errors": errors, "counts": counts,
           "ordinary_details": details, "retained_by_parent_distance": by_distance,
           "note": "Retained display hypotheses, not GT accuracy or certified CAD. Parent distance is a binning proxy."}
    (root / "roi_split_audit.json").write_text(json.dumps(out, indent=2, sort_keys=True)+"\n")
    print(json.dumps(out, indent=2, sort_keys=True))
    sys.exit(0 if out["pass"] else 1)
if __name__ == "__main__":
    main()
