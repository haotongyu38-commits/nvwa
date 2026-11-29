#!/usr/bin/env python3
"""Summarize B53 DiagnosticArray messages from a ROS Humble sqlite3 bag.
Metrics are diagnostic counts, not ground-truth precision or recall.
"""
import argparse
import collections
import json
import pathlib
import sqlite3

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", help="bag directory, or a case directory containing bag/")
    args = parser.parse_args()
    root = pathlib.Path(args.bag)
    if (root / "bag").is_dir():
        root = root / "bag"
    files = sorted(root.glob("*.db3"))
    if not files:
        parser.error("no sqlite3 rosbag .db3 files found")
    from rclpy.serialization import deserialize_message
    from diagnostic_msgs.msg import DiagnosticArray
    summary = collections.Counter()
    classes = collections.Counter()
    sync = collections.Counter()
    sources = collections.Counter()
    frames = 0
    for f in files:
        with sqlite3.connect(f.resolve().as_uri() + "?mode=ro", uri=True) as db:
            for (raw,) in db.execute(
                "SELECT messages.data FROM messages JOIN topics ON messages.topic_id=topics.id "
                "WHERE topics.name=? ORDER BY messages.timestamp",
                ("/br/diagnostics/b53_task_preview",)):
                msg = deserialize_message(raw, DiagnosticArray)
                if not msg.status or msg.status[0].name != "b53/frame":
                    continue
                frames += 1
                fields = {v.key: v.value for v in msg.status[0].values}
                sync[fields.get("rgbd_sync", "NOT_REPORTED")] += 1
                for key in ("rgbd_recovery_count","rgbd_pose_guided","rgbd_independent",
                            "rgbd_recovered_processed","weighted_stable","tower_candidates","unresolved_top"):
                    try:
                        summary[key] += int(fields[key])
                        summary[key+"_reported_frames"] += 1
                    except (KeyError, ValueError):
                        pass
                if fields.get("flip_ready") == "true":
                    summary["flip_ready_frames"] += 1
                if fields.get("rgbd_recovery_scan") == "true":
                    summary["recovery_scan_frames"] += 1
                for row in msg.status[1:]:
                    if not row.name.startswith(("b53/instance/","b53/pose/")):
                        continue
                    v = {x.key:x.value for x in row.values}
                    classes[v.get("class_id","NOT_REPORTED")] += 1
                    sources[v.get("source","NOT_REPORTED")] += 1
    print(json.dumps({"diagnostic_frames":frames,"sync":dict(sync),
        "sum_of_frame_counts":dict(summary),"class_rows":dict(classes),
        "source_rows":dict(sources)}, ensure_ascii=False, indent=2))
    if frames == 0:
        raise SystemExit("No B53 task diagnostic frames found")

if __name__ == "__main__":
    main()
