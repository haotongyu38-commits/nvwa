#!/usr/bin/env python3
"""Bounded metadata-only B54 session trace. No images, depth arrays or console spam."""
import argparse
import gzip
import json
import os
import signal
import time
from pathlib import Path

TOPICS = (
    "/br/diagnostics/b54_jitter",
    "/br/diagnostics/b53_task_preview",
    "/br/diagnostics/box_pipeline_stats",
    "/br/diagnostics/cuboid_frame_status",
    "/br/diagnostics/seg_frame",
)

def main():
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    # Each record is an independent gzip member. Flush every second so a
    # sudden process exit loses at most the last buffered batch.
    limit = 64 * 1024 * 1024
    batch = []
    counts = {}
    total = 0
    stopping = False
    rclpy.init()
    node = rclpy.create_node("b54_debug_capture")
    qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
    def stop(*_):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    def append(record):
        batch.append(json.dumps(record, ensure_ascii=False, separators=(",", ":")) + "\n")
    def callback(topic, msg):
        counts[topic] = counts.get(topic, 0) + 1
        append({"topic": topic, "recv_mono_ns": time.monotonic_ns(),
                "stamp_ns": msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                "frame_id": msg.header.frame_id,
                "rows": [{"name": s.name, "level": s.level, "message": s.message,
                          "values": [[v.key, v.value] for v in s.values]} for s in msg.status]})
    subscriptions = [node.create_subscription(DiagnosticArray, t, lambda msg, t=t: callback(t, msg), qos) for t in TOPICS]
    with args.output.open("xb") as out:
        def flush():
            nonlocal total
            if not batch:
                return
            payload = gzip.compress("".join(batch).encode("utf-8"), compresslevel=1)
            batch.clear()
            if total + len(payload) > limit:
                # Preserve the latest interval rather than fill the disk.
                out.seek(0)
                out.truncate()
                total = 0
                out.write(gzip.compress(b'{"event":"rotation","prior_history_discarded":true}\n'))
                total = out.tell()
            out.write(payload)
            total += len(payload)
            out.flush()
        append({"event": "start", "unix_ns": time.time_ns(), "revision": os.getenv("B54_DEBUG_REVISION", ""),
                "domain": os.getenv("ROS_DOMAIN_ID", ""), "topics": TOPICS})
        flush()
        last = time.monotonic()
        try:
            while not stopping and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.1)
                if time.monotonic()-last >= 1. or len(batch)>=120:
                    append({"event":"heartbeat","recv_mono_ns":time.monotonic_ns(),"received":counts.copy()})
                    flush()
                    last = time.monotonic()
        finally:
            append({"event":"stop","received":counts.copy()})
            flush()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

if __name__ == "__main__":
    main()
