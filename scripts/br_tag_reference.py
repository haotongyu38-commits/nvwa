#!/usr/bin/env python3
"""B53-01 reference smoke test: reuse the original detector on ROS images.

Deliberately diagnostic JSON only. Does not open V4L2, publish TF, or authorize
motion. The external detector source/config/weights remain read-only.
"""
import argparse
import hashlib
import importlib.util
import json
import math
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def load_detector(source, config_path, engine, model_path, logger):
    spec = importlib.util.spec_from_file_location("nvwa_original_tag_detector", source)
    if spec is None or spec.loader is None:
        raise RuntimeError("cannot import original detector source")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    original = module.AprilTagDetectorNode
    # Reuse exact inference methods without the original ROS node constructor,
    # camera capture, timer, publishing or destructor.
    methods = ("_initialize_detector", "_record_from_detection", "_detect_classical",
               "_order_quad", "_rectify_quad_roi", "_decode_roi", "_run_yolo",
               "_decode_localized_quad", "_detect_obb", "_detect_pose",
               "_detect_yolo", "_infer")
    cls = type("ReferenceInference", (), {
        name: original.__dict__[name] for name in methods
    })
    # Preserve the original record formatter and add native decoder quality.
    # Do not infer hamming from detector confidence or OBB geometry.
    def record_with_hamming(detection, *args, **kwargs):
        record = original._record_from_detection(detection, *args, **kwargs)
        value = getattr(detection, "hamming", None)
        record["hamming"] = int(value) if value is not None else None
        return record
    cls._record_from_detection = staticmethod(record_with_hamming)
    detector = cls()
    detector.get_logger = lambda: logger
    with open(config_path, encoding="utf-8") as stream:
        detector.config = json.load(stream)
    cfg = detector.config.setdefault("detector", {})
    detector.engine = engine or str(cfg.get("engine", "")).lower()
    if detector.engine not in {"classical", "yolo_obb", "yolo_pose"}:
        raise ValueError("select a supported detector engine explicitly")
    if model_path:
        cfg["model_path"] = model_path
    if detector.engine != "classical":
        # Require an explicit path instead of interpreting a stale relative path.
        if not model_path or not Path(model_path).is_file():
            raise FileNotFoundError("explicit existing --model required for YOLO")
    detector.processing_scale = float(cfg.get("processing_scale", 1.0))
    if not math.isfinite(detector.processing_scale) or not .1 <= detector.processing_scale <= 1.:
        raise ValueError("invalid processing_scale")
    detector._initialize_detector()
    return detector


def filter_records(records, width, height, family, max_hamming=0, min_margin=0.):
    """Keep decoded, ordered native corners; never promote OBB-only output."""
    accepted = {}
    duplicates = set()
    for rec in records:
        if rec.get("decoded") is False or rec.get("family") != family:
            continue
        try:
            tag_id = rec["id"]
            points = np.asarray(rec["tag_corners"], dtype=np.float32)
            margin = float(rec["decision_margin"])
            hamming = rec.get("hamming")
            if (not isinstance(hamming, int) or isinstance(hamming, bool)
                    or not 0 <= hamming <= max_hamming or margin < min_margin):
                continue
            if (not isinstance(tag_id, int) or tag_id < 0 or points.shape != (4, 2)
                    or not np.isfinite(points).all() or not math.isfinite(margin)):
                continue
            if (np.any(points < 1) or np.any(points[:, 0] >= width - 1)
                    or np.any(points[:, 1] >= height - 1)
                    or not cv2.isContourConvex(points)
                    or abs(cv2.contourArea(points)) < 16):
                continue
        except (KeyError, ValueError, TypeError, cv2.error):
            continue
        if tag_id in accepted:
            duplicates.add(tag_id)
        accepted[tag_id] = {"family": family, "id": tag_id,
                            "tag_corners": points.tolist(), "decision_margin": margin,
                            "localizer": str(rec.get("localizer", "")),
                            "hamming": hamming}
    for tag_id in duplicates:
        accepted.pop(tag_id, None)
    return list(accepted.values()), sorted(duplicates)


class ReferenceNode(Node):
    def __init__(self, args):
        super().__init__("br_tag_reference")
        self.args = args
        self.detector = load_detector(args.source, args.config, args.engine,
                                      args.model, self.get_logger())
        self.family = args.family
        if self.detector.config["detector"].get("family", "tag36h11") != self.family:
            raise ValueError("explicit --family must match original detector config")
        self.bridge = CvBridge()
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.future = None
        self.active = None
        self.latest_stamp = 0
        self.generation = 0
        self.published_valid = False
        self.last_stamp = 0
        self.pub = self.create_publisher(String, args.output, 10)
        self.sub = self.create_subscription(Image, args.image, self.receive,
                                            qos_profile_sensor_data)
        self.timer = self.create_timer(.02, self.tick)
        self.get_logger().info("diagnostic reference only; original source SHA256="
                               + hashlib.sha256(Path(args.source).read_bytes()).hexdigest())

    def emit(self, stamp, frame, records, reason, duplicates=(), ms=None):
        msg = String()
        msg.data = json.dumps(dict(diagnostic_only=True, camera_id=self.args.camera,
                                  frame_id=frame, stamp_ns=stamp, records=records,
                                  reason=reason, duplicates=list(duplicates),
                                  inference_ms=ms), allow_nan=False)
        self.pub.publish(msg)
        self.published_valid = bool(records)
        self.last_stamp = stamp

    def invalidate(self, stamp, frame, reason):
        self.pending = None
        self.generation += 1
        self.emit(stamp, frame, [], reason)

    def receive(self, msg):
        stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        now = self.get_clock().now().nanoseconds
        if msg.header.frame_id != self.args.frame:
            self.invalidate(stamp, msg.header.frame_id, "WRONG_FRAME")
            return
        if stamp <= 0 or stamp > now or now - stamp >= self.args.ttl_ms * 1000000:
            self.invalidate(stamp, msg.header.frame_id, "INVALID_STAMP")
            return
        if stamp <= self.latest_stamp:
            self.invalidate(stamp, msg.header.frame_id, "REPLAY_OR_CLOCK_RESET")
            return
        self.latest_stamp = stamp
        self.pending = (stamp, self.generation, msg)

    def tick(self):
        now = self.get_clock().now().nanoseconds
        ttl = self.args.ttl_ms * 1000000
        if self.published_valid and (now < self.last_stamp or now - self.last_stamp >= ttl):
            self.invalidate(self.last_stamp, self.args.frame, "EXPIRED")
        if self.future is not None and self.future.done():
            stamp, generation, msg = self.active
            try:
                records, ms = self.future.result()
                now = self.get_clock().now().nanoseconds
                if generation == self.generation and 0 <= now - stamp < ttl:
                    accepted, dup = filter_records(records, msg.width, msg.height, self.family,
                                                   self.args.max_hamming, self.args.min_margin)
                    reason = "DECODED_DIAGNOSTIC" if accepted else "NO_UNIQUE_DECODE"
                    self.emit(stamp, self.args.frame, accepted, reason, dup, ms)
                elif generation == self.generation:
                    self.invalidate(stamp, self.args.frame, "RESULT_EXPIRED")
            except Exception as exc:
                self.get_logger().error(str(exc))
                self.invalidate(stamp, self.args.frame, "INFERENCE_ERROR")
            finally:
                self.future = None
                self.active = None
        if self.future is None and self.pending is not None:
            stamp, generation, msg = self.pending
            self.pending = None
            now = self.get_clock().now().nanoseconds
            if generation != self.generation or not 0 <= now - stamp < ttl:
                return
            try:
                image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                self.active = (stamp, generation, msg)
                self.future = self.pool.submit(self.detector._infer, image)
            except Exception as exc:
                self.get_logger().error(str(exc))
                self.invalidate(stamp, self.args.frame, "IMAGE_ERROR")

    def close(self):
        self.pool.shutdown(wait=True, cancel_futures=True)


def main():
    from rclpy.utilities import remove_ros_args
    import sys
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("source", "config", "image", "camera", "frame", "family"):
        p.add_argument("--" + name, required=True)
    p.add_argument("--engine", choices=["classical", "yolo_obb", "yolo_pose"])
    p.add_argument("--model")
    p.add_argument("--output", default="/br/diagnostics/tag_reference")
    p.add_argument("--ttl-ms", type=int, default=300)
    p.add_argument("--max-hamming", type=int, default=0)
    p.add_argument("--min-margin", type=float, default=0.)
    args = p.parse_args(remove_ros_args(args=sys.argv)[1:])
    if (args.ttl_ms <= 0 or args.max_hamming < 0 or not math.isfinite(args.min_margin)
            or args.min_margin < 0 or not args.output.startswith("/br/diagnostics/")):
        p.error("positive TTL, valid decoder quality limits and diagnostic namespace required")
    rclpy.init()
    node = None
    try:
        node = ReferenceNode(args)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
