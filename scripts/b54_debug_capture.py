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

def diagnostic_level(value):
    # ROS2 Humble diagnostic_msgs/DiagnosticStatus.level is a byte.
    # Python bindings may return bytes rather than an integer.
    if isinstance(value, (bytes, bytearray, memoryview)):
        raw = bytes(value)
        if len(raw) != 1:
            raise ValueError("diagnostic level must contain one byte")
        return raw[0]
    n = int(value)
    if not 0 <= n <= 255:
        raise ValueError("diagnostic level out of byte range")
    return n

class Log:
    def __init__(self, path, meta, limit=LIMIT):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.meta = meta
        self.limit = limit
        self.count = self.segment = 0
        self.counts = Counter()
        self.record_errors = Counter()
        self.window = Counter()
        self.reasons = Counter()
        self.last_frame = {}
        self.open()

    def open(self):
        self.file = self.path.open("wb")
        self.gz = gzip.GzipFile(fileobj=self.file, mode="wb", compresslevel=1)
        self.emit({"kind": "session", **self.meta, "segment": self.segment,
                   "limit_compressed_bytes": self.limit})

    def emit(self, row):
        self.gz.write((json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8"))

    def record(self, topic, msg):
        rows = []
        for s in msg.status:
            row = {"name": s.name, "message": s.message,
                   "values": [[v.key, v.value] for v in s.values]}
            try:
                row["level"] = diagnostic_level(s.level)
            except (TypeError, ValueError, OverflowError) as exc:
                # Keep all measurement keys even if severity metadata is bad.
                row["level"] = None
                row["level_error"] = str(exc)
                row["level_raw"] = repr(s.level)
                self.record_errors[topic] += 1
            rows.append(row)
        self.emit({"kind": "diag", "topic": topic, "rx_monotonic_ns": time.monotonic_ns(),
                   "stamp_ns": msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                   "frame_id": msg.header.frame_id, "rows": rows})
        if self.meta.get("b131_events") and topic == TOPICS[0] and rows and rows[0]["name"] == "b53/frame":
            info = dict(rows[0]["values"])
            self.last_frame = info
            self.window["frames"] += 1
            self.window["target"] += (info.get("b131_parent", "-1") != "-1" or info.get("b131_proposal") in ("RAW_SEG_PAIR", "RAW_WEAK_SEG_PAIR", "CROP_SEG_PAIR"))
            self.window["crop"] += info.get("b131_crop_pass") == "true"
            self.window["pair"] += info.get("b131_children") in ("CURRENT_LOCAL_MASK_PAIR", "PAIR_DET_SEG")
            self.window["queued"] += info.get("b131_result") == "PREVIEW_QUEUED"
            self.reasons[info.get("b131_result", "FRAME_SKIPPED")] += 1
        self.count += 1
        self.counts[topic] += 1

    def report_window(self):
        if not self.meta.get("b131_events"):
            return
        v, w = self.last_frame, self.window
        line = (f"{time.strftime('%H:%M:%S')} seq={v.get('sequence', '-')} frames={w['frames']} "
                f"targets={w['target']} crops={w['crop']} pairs={w['pair']} preview_queued={w['queued']} "
                f"capture_enqueued={v.get('b131_capture_enqueued', '-')} "
                f"capture_dropped={v.get('b131_capture_dropped', '-')} results={dict(self.reasons)}")
        with (self.path.parent/"live.log").open("a", encoding="utf-8") as f:
            print(line, file=f)
        self.window.clear()
        self.reasons.clear()

    def flush(self):
        self.gz.flush()
        self.file.flush()
        if self.file.tell() >= self.limit:
            self.close("rotation")
            previous = self.path.with_name("previous.jsonl.gz")
            if self.meta.get("b131_events") and previous.exists():
                older = self.path.with_name("previous_2.jsonl.gz")
                if older.exists():
                    os.replace(older, self.path.with_name("previous_3.jsonl.gz"))
                os.replace(previous, older)
            os.replace(self.path, previous)
            self.segment += 1
            self.open()

    def close(self, reason):
        self.emit({"kind": "end", "reason": reason, "received_total": self.count,
                   "monotonic_ns": time.monotonic_ns(), "topic_counts": dict(self.counts), "record_errors": dict(self.record_errors)})
        self.gz.close()
        self.file.close()

def self_test():
    import tempfile
    from types import SimpleNamespace as S
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder)/"latest.jsonl.gz"
        log = Log(path, {"schema": 1}, 1)
        msg = S(header=S(stamp=S(sec=1,nanosec=23),frame_id="camera"),
                status=[S(name="test",level=level,message="ok",values=[S(key="id",value="1"),S(key="id",value="2")])
                        for level in (b'\x00', b'\x01', b'\x02', b'\x03', 0, 1, bytearray([2]), memoryview(b'\x03'), b'')])
        log.record(TOPICS[0],msg)
        log.flush()
        log.record(TOPICS[1],msg)
        log.close("test")
        with gzip.open(path,"rt") as f:
            rows = [json.loads(x) for x in f]
        assert rows[0]["segment"] == 1 and rows[1]["stamp_ns"] == 1000000023
        assert rows[1]["rows"][0]["values"] == [["id","1"],["id","2"]]
        assert [r["level"] for r in rows[1]["rows"]] == [0,1,2,3,0,1,2,3,None]
        assert rows[1]["rows"][-1]["values"] == [["id","1"],["id","2"]]
        assert rows[-1]["received_total"] == 2
        assert rows[-1]["record_errors"] == {TOPICS[0]:1, TOPICS[1]:1}
        with gzip.open(Path(folder)/"previous.jsonl.gz","rt") as f:
            assert json.loads(list(f)[-1])["reason"] == "rotation"
    print("PASS: Humble byte severity 0-3, integer severity, malformed severity preservation, gzip JSONL, rotation and clean close")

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
    if os.environ.get("B131_CAPTURE") == "events":
        meta["b131_events"] = True
        meta["experiment_env"] = {k: v for k, v in os.environ.items() if k.startswith(
            ("B123_", "B128_", "B129_", "B130_", "B131_"))}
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
        log.report_window()
        publishers = {t: node.count_publishers(t) for t in TOPICS}
        log.emit({"kind":"health","monotonic_ns":time.monotonic_ns(),
                  "publisher_counts":publishers,"topic_counts":dict(log.counts), "record_errors":dict(log.record_errors)})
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
        log.report_window()
        print("[B54] Debug recorder stopped:", reason, "messages:", log.count,
              "topics:", dict(log.counts), flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
