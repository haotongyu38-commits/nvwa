#!/usr/bin/env python3
"""B129 T1: verify per-size seam accounting; never count inferred display copies."""
import collections
import gzip
import json
import pathlib
import sys

REJECT = ("index_rejected", "anchor_rejected", "support_rejected",
          "angle_rejected", "rms_rejected", "seam_length_rejected",
          "grazing_rejected", "axes_rejected", "transverse_rejected",
          "unexplained_rejected", "foreign_rejected", "coverage_rejected",
          "vertices_rejected", "projected_clipped_rejected", "silhouette_rejected")
PRODUCER = ("producer_delegated", "producer_quality_rejected",
            "producer_angle_rejected", "producer_intersection_rejected",
            "producer_strip_rejected", "producer_interval_rejected",
            "producer_bins_rejected", "producer_added")

def main():
    if len(sys.argv) != 2:
        sys.exit("Usage: python3 scripts/b129_dual_audit.py RUN_DIRECTORY")
    root = pathlib.Path(sys.argv[1])
    report = {"frames": 0, "ordinary_rows": 0, "no_cad_rows": 0,
              "copied_display_rows": 0, "errors": [], "all": {}, "no_cad": {}}
    with gzip.open(root / "geometry.jsonl.gz", "rt") as stream:
        for line in stream:
            frame = json.loads(line)
            report["frames"] += 1
            for status in frame["status"]:
                name = status["name"]
                v = status["values"]
                if name.startswith("b54/inferred_display/"):
                    report["copied_display_rows"] += 1
                if not name.startswith("b53/instance/"):
                    continue
                report["ordinary_rows"] += 1
                no_cad = v.get("geom_cad_available") == "false"
                report["no_cad_rows"] += int(no_cad)
                for size in ("350", "200"):
                    p = "dual_face_scale_" + size + "_"
                    try:
                        keys = (*REJECT, *PRODUCER, "seams", "available_seams",
                                "accepted_seams", "rejected_seams",
                                "producer_pairs", "producer_outcomes",
                                "producer_measured_seams", "ambiguity_events",
                                "pair_pass", "coverage_evaluated", "projection_evaluated")
                        n = {k: int(v[p+k]) for k in keys}
                        complete = v[p+"consumer_complete"] == "true"
                    except (KeyError, ValueError) as exc:
                        report["errors"].append([frame["frame_id"], name, size, str(exc)])
                        continue
                    def check(test, reason):
                        if not test:
                            report["errors"].append([frame["frame_id"], name, size, reason])
                    check(sum(n[k] for k in REJECT) == n["rejected_seams"], "reject subtotal")
                    check(n["seams"] == n["rejected_seams"] + n["accepted_seams"], "consumer closure")
                    check(sum(n[k] for k in PRODUCER) == n["producer_outcomes"] == n["producer_pairs"], "producer closure")
                    check(n["available_seams"] == n["producer_measured_seams"] + n["producer_added"], "available closure")
                    check(n["seams"] <= n["available_seams"], "visited exceeds available")
                    check(not complete or n["seams"] == n["available_seams"], "complete scan mismatch")
                    if p+"joint_size_pass" in v:
                        joint_keys = ("joint_size_pass", "joint_center_attempts",
                                      "joint_center_candidates", "joint_center_infeasible",
                                      "joint_face_rejected", "joint_accepted")
                        try:
                            n.update({k: int(v[p+k]) for k in joint_keys})
                        except (KeyError, ValueError) as exc:
                            report["errors"].append([frame["frame_id"], name, size, str(exc)])
                            continue
                        check(n["joint_size_pass"] <= n["pair_pass"], "joint size count")
                        check(n["joint_center_attempts"] <= n["joint_size_pass"], "joint center count")
                        check(n["joint_center_candidates"] <= 5*n["joint_center_attempts"], "joint search bound")
                        check(n["joint_center_infeasible"] <= n["joint_center_attempts"], "joint infeasible count")
                        check(n["joint_accepted"] <= n["accepted_seams"], "joint accepted count")
                        check(n["joint_accepted"] <= n["joint_center_attempts"], "joint acceptance bound")
                    n["unvisited_seams"] = n["available_seams"] - n["seams"]
                    n["instances_with_seams"] = int(n["seams"] > 0)
                    n["incomplete_nonempty_scans"] = int(n["available_seams"] > 0 and not complete)
                    for group in ("all", "no_cad") if no_cad else ("all",):
                        report[group].setdefault(size, collections.Counter()).update(n)
    if report["frames"] == 0 or report["ordinary_rows"] == 0:
        report["errors"].append("empty replay or no ordinary instances")
    report["pass"] = not report["errors"]
    out = root / "dual_t1_audit.json"
    out.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(json.dumps(report, indent=2, sort_keys=True))
    sys.exit(0 if report["pass"] else 1)

if __name__ == "__main__":
    main()
