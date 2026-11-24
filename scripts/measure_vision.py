#!/usr/bin/env python3
"""Read-only ROS output age / acquisition rate observer. Does not command robots."""
import argparse
import json
import math
import time
from collections import deque
from pathlib import Path

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nvwa_interfaces.msg import CuboidKeypoints, CuboidPose, LogoDetection, LogoAlignment, MustikaPose, TrDetections
from sensor_msgs.msg import Image
from vision_metrics import StreamStats, summary


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("role", choices=("br", "tr"))
    ap.add_argument("--seconds", type=float, default=30.)
    ap.add_argument("--image-topic", default=None, help="Optional camera topic; receiving raw images adds DDS overhead")
    ap.add_argument("--output", type=Path)
    args = ap.parse_args()
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 300:
        ap.error("seconds must be 1..300")
    if args.output and args.output.exists():
        ap.error("refusing to overwrite report")
    rclpy.init()
    node = rclpy.create_node("nvwa_vision_metrics")
    qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT)
    streams = {}
    subs = []
    skew = deque(maxlen=20000)
    pose_total = pose_valid = depth_matched = fused = 0
    pose_seen = set()
    pose_keys = deque(maxlen=20000)

    def callback(name, msg):
        nonlocal pose_total, pose_valid, depth_matched, fused
        stamp = msg.header.stamp.sec*1000000000 + msg.header.stamp.nanosec
        ros = node.get_clock().now().nanoseconds
        if not 0 <= msg.header.stamp.nanosec < 1000000000:
            stamp = -1
        streams[name].add(msg.header.frame_id, stamp, ros, time.monotonic())
        if isinstance(msg, CuboidPose) and msg.header.frame_id and 0 < stamp <= ros:
            # Pose metrics are per detected object, not per acquisition.
            key = (msg.header.frame_id, stamp, msg.detection_index)
            if key in pose_seen:
                return
            if len(pose_keys) == pose_keys.maxlen:
                pose_seen.remove(pose_keys[0])
            pose_keys.append(key)
            pose_seen.add(key)
            pose_total += 1
            pose_valid += int(msg.pose_valid)
            depth_matched += int(msg.depth_frame_matched)
            fused += int(msg.pose_valid and msg.quality == "GEOMETRIC_FUSION")
            if msg.depth_frame_matched and math.isfinite(msg.depth_time_offset_ms):
                skew.append(abs(msg.depth_time_offset_ms))

    def subscribe(typ, topic):
        streams[topic] = StreamStats()
        subs.append(node.create_subscription(typ, topic, lambda m, name=topic: callback(name, m), qos))

    if args.role == "br":
        for typ, topic in ((CuboidKeypoints, "/br/vision/cuboid_keypoints"),
                           (CuboidPose, "/br/vision/cuboid_poses"),
                           (LogoDetection, "/br/vision/meic_logo_detection"),
                           (LogoAlignment, "/br/vision/meic_logo_alignment"),
                           (MustikaPose, "/br/vision/mustika_pose")):
            subscribe(typ, topic)
    else:
        subscribe(TrDetections, "/tr/vision/detections")
    if args.image_topic:
        subscribe(Image, args.image_topic)
    try:
        start = time.monotonic()
        while time.monotonic()-start < args.seconds and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
        elapsed = max(time.monotonic()-start, 1e-9)
        result = {"role": args.role, "duration_s": elapsed,
                  "streams": {name: s.report(elapsed) for name, s in streams.items()},
                  "notes": ["Rates count distinct (optical frame, acquisition timestamp) observed at subscriber.",
                            "No-detection frames may not publish; output rate is not camera FPS.",
                            "Age is acquisition-to-observer ROS time, including DDS and subscriber overhead; requires a common clock.",
                            "Initial discovery interval is included. No messages means no measured latency.",
                            "No accuracy, missed-frame rate or hardware safety claim."]}
        if args.role == "br":
            result["cuboid_per_detection"] = {"total": pose_total, "valid": pose_valid,
                "depth_matched": depth_matched, "geometric_fusion": fused,
                "abs_depth_skew_ms_retained": summary(skew)}
        text = json.dumps(result, indent=2, allow_nan=False)
        print(text)
        if args.output:
            with args.output.open("x") as f:
                f.write(text+"\n")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
