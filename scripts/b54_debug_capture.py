#!/usr/bin/env python3
"""Record B54 diagnostic streams to one bounded, compressed JSONL file."""
import argparse
import gzip
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from collections import Counter

TOPICS = (
    "/br/diagnostics/b54_trace",
    "/br/diagnostics/b54_gui_trace",
    "/br/diagnostics/b54_jitter",
    "/br/diagnostics/b53_task_preview",
    "/br/diagnostics/box_pipeline_stats",
    "/br/diagnostics/cuboid_frame_status",
    "/br/diagnostics/seg_frame",
)
LIMIT = 64 * 1024 * 1024  # compressed bytes per rolling file

def command(*args):
    try:
        return subprocess.check_output(args, text=True, stderr=subprocess.DEVNULL, timeout=3).strip()
    except (OSError, subprocess.SubprocessError):
        return ""

class Log:
    def __init__(self, path, meta, limit=LIMIT):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.meta = meta
        self.limit = limit
        self.count = self.segment = 0
        self.counts = Counter()
        self.open()

    def open(self):
        self.file = self.path.open("wb")
        self.gz = gzip.GzipFile(fileobj=self.file, mode="wb", compresslevel=1)
        self.emit({"kind": "session", **self.meta, "segment": self.segment,
                   "limit_compressed_bytes": self.limit})

    def emit(self, row):
        self.gz.write((json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8"))

    def record(self, topic, msg):
        self.emit({"kind": "diag", "topic": topic, "rx_monotonic_ns": time.monotonic_ns(),
                   "stamp_ns": msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                   "frame_id": msg.header.frame_id,
                   "rows": [{"name": s.name, "level": int(s.level), "message": s.message,
                             "values": [[v.key, v.value] for v in s.values]} for s in msg.status]})
        self.count += 1
        self.counts[topic] += 1

    def flush(self):
        self.gz.flush()
        self.file.flush()
        if self.file.tell() >= self.limit:
            self.close("rotation")
            previous = self.path.with_name("previous.jsonl.gz")
            os.replace(self.path, previous)
            self.segment += 1
            self.open()

    def close(self, reason):
        self.emit({"kind": "end", "reason": reason, "received_total": self.count,
                   "monotonic_ns": time.monotonic_ns(), "topic_counts": dict(self.counts)})
        self.gz.close()
        self.file.close()

def self_test():
    import tempfile
    from types import SimpleNamespace as S
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder)/"latest.jsonl.gz"
        log = Log(path, {"schema": 1}, 1)
        msg = S(header=S(stamp=S(sec=1,nanosec=23),frame_id="camera"),
                status=[S(name="test",level=0,message="ok",values=[S(key="id",value="1"),S(key="id",value="2")])])
        log.record(TOPICS[0],msg)
        log.flush()
        log.record(TOPICS[1],msg)
        log.close("test")
        with gzip.open(path,"rt") as f:
            rows = [json.loads(x) for x in f]
        assert rows[0]["segment"] == 1 and rows[1]["stamp_ns"] == 1000000023
        assert rows[1]["rows"][0]["values"] == [["id","1"],["id","2"]]
        assert rows[-1]["received_total"] == 2
        with gzip.open(Path(folder)/"previous.jsonl.gz","rt") as f:
            assert json.loads(list(f)[-1])["reason"] == "rotation"
    print("PASS: gzip JSONL, duplicate keys, timestamps, rotation and clean close")

def main():
    p = argparse.ArgumentParser()
    p.add_argument("output", nargs="?")
    p.add_argument("--config", default=os.environ.get("B54_CAMERA_CONFIG", ""))
    p.add_argument("--self-test", action="store_true")
    args = p.parse_args()
    if args.self_test:
        self_test()
        return
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.signals import SignalHandlerOptions

    if not args.output:
        p.error("output path is required")
    path = Path(args.output)
    if path.exists():
        raise FileExistsError(path)
    config = Path(args.config).read_text(encoding="utf-8") if args.config else ""
    meta = {"schema": 1, "start_unix_ns": time.time_ns(),
            "start_monotonic_ns": time.monotonic_ns(),
            "git_commit": command("git", "rev-parse", "HEAD"),
            "git_dirty": command("git", "status", "--porcelain", "--untracked-files=no"),
            "ros_domain": os.environ.get("ROS_DOMAIN_ID", ""),
            "config_yaml": config, "topics": TOPICS}
    log = Log(path, meta)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("b54_debug_capture")
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    stop = False
    reason = 'context_shutdown'
    def quit_handler(signum, _):
        nonlocal stop, reason
        stop = True
        reason = signal.Signals(signum).name
    signal.signal(signal.SIGINT, quit_handler)
    signal.signal(signal.SIGTERM, quit_handler)
    subscriptions = [node.create_subscription(DiagnosticArray, topic,
                    lambda msg, t=topic: log.record(t, msg), qos) for topic in TOPICS]
    log.emit({"kind":"ready", "monotonic_ns":time.monotonic_ns(), "pid":os.getpid()})
    log.flush()
    print("[B54] Debug recorder READY:", path, flush=True)
    next_flush = time.monotonic()+1.
    next_health = time.monotonic()+2.
    linked = False
    def health():
        publishers = {t: node.count_publishers(t) for t in TOPICS}
        log.emit({"kind":"health","monotonic_ns":time.monotonic_ns(),
                  "publisher_counts":publishers,"topic_counts":dict(log.counts)})
        print("[B54] Debug messages:", log.count, "publishers:", publishers, flush=True)
    def publish_latest():
        # A failed/empty startup must not overwrite the last useful log.
        link = path.parent/"last_valid.jsonl.gz"
        temp = path.parent/(".last_valid."+str(os.getpid()))
        try:
            temp.symlink_to(path.name)
            os.replace(temp,link)
        finally:
            if temp.is_symlink():
                temp.unlink()
    try:
        while not stop and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
            if log.count and not linked:
                log.flush()
                publish_latest()
                linked = True
            if time.monotonic() >= next_health:
                health()
                next_health = time.monotonic()+2.
            if time.monotonic() >= next_flush:
                log.flush()
                next_flush = time.monotonic()+1.
    except Exception as exc:
        reason = type(exc).__name__ + ": " + str(exc)
        raise
    finally:
        supervisor = os.environ.get("B54_DEBUG_SUPERVISOR", "")
        if supervisor:
            try:
                log.emit({"kind":"supervisor","detail":Path(supervisor).read_text(encoding="utf-8")})
            except OSError:
                pass
        log.close(reason)
        print("[B54] Debug recorder stopped:", reason, "messages:", log.count,
              "topics:", dict(log.counts), flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
