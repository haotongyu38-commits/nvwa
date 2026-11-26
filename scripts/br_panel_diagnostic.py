#!/usr/bin/env python3
"""BR-only diagnostic association; never publish a target command or authorization."""
import argparse
from collections import OrderedDict
import json
import sys

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import String
from panel_observation import associate, PanelConsensus


def unpack_led(msg):
    if not msg.status or msg.status[0].name != "led/frame":
        raise ValueError("unexpected diagnostic source")
    def fields(status):
        data = {x.key: x.value for x in status.values}
        if len(data) != len(status.values):
            raise ValueError("duplicate diagnostic fields")
        return data
    meta = fields(msg.status[0])
    if meta.get("diagnostic_only") != "true":
        raise ValueError("not a reviewed diagnostic")
    boxes = []
    for status in msg.status[1:]:
        if not status.name.startswith("led/candidate/") or status.message != "COLOR_CANDIDATE":
            raise ValueError("unexpected candidate")
        boxes.append(fields(status))
    if len(boxes) != int(meta["count"]):
        raise ValueError("count mismatch")
    return dict(diagnostic_only=True, stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                frame_id=msg.header.frame_id, image_width=int(meta["image_width"]),
                image_height=int(meta["image_height"]), reason=msg.status[0].message, boxes=boxes)


class PanelNode(Node):
    def __init__(self, args):
        super().__init__("br_panel_diagnostic")
        self.ttl = args.ttl_ms * 10**6
        self.consensus = PanelConsensus(ttl_ns=self.ttl, min_frames=args.min_frames,
                                        min_span_ns=args.min_span_ms * 10**6,
                                        max_gap_ns=args.max_gap_ms * 10**6)
        self.tags, self.leds = OrderedDict(), OrderedDict()
        self.latest = {"tag": 0, "led": 0}
        self.last_output = 0
        self.barrier = 0
        self.live = False
        self.last_reason = "NO_DATA"
        self.last_label = None
        self.last_led = None
        self.pub = self.create_publisher(String, args.output, 1)
        self.tag_sub = self.create_subscription(String, args.tag, self.tag_cb, 10)
        self.led_sub = self.create_subscription(DiagnosticArray, args.led, self.led_cb, 10)
        self.timer = self.create_timer(.02, self.tick)

    def emit(self, result):
        msg = String()
        msg.data = json.dumps(result, allow_nan=False)
        self.pub.publish(msg)
        self.last_reason = result.get("reason", "")
        self.live = result.get("valid", False)
        if self.live:
            self.last_output = result["stamp_ns"]

    def invalidate(self, reason, stamp=0):
        self.tags.clear()
        self.leds.clear()
        self.barrier = max(self.barrier, stamp, self.last_output)
        self.emit(self.consensus.reset(reason))

    def tag_cb(self, msg):
        try:
            record = json.loads(msg.data)
            self.receive("tag", record)
        except (ValueError, TypeError, KeyError, AttributeError, IndexError):
            self.invalidate("MALFORMED_TAG", max(self.latest.values()))

    def led_cb(self, msg):
        try:
            self.receive("led", unpack_led(msg))
        except (ValueError, TypeError, KeyError, AttributeError, IndexError):
            self.invalidate("MALFORMED_LED", max(self.latest.values()))

    def receive(self, source, obs):
        now = self.get_clock().now().nanoseconds
        stamp = obs["stamp_ns"]
        if type(stamp) is not int or stamp <= 0 or not 0 <= now-stamp < self.ttl:
            self.invalidate("INVALID_OR_EXPIRED_INPUT", max(self.latest.values()))
            return
        # The tag observer may publish a transient waiting status before the
        # exact CameraInfo arrives, then a definitive record at the same stamp.
        # Waiting is not a second independent observation or a negative decode.
        if source == "tag" and obs.get("reason") == "WAITING_EXACT_CAMERA_INFO":
            return
        if stamp <= self.latest[source]:
            self.invalidate("REPEATED_OR_REORDERED_INPUT", max(self.latest.values()))
            return
        self.latest[source] = stamp
        if source == "tag":
            if (obs.get("reason") != "NATIVE_PIXEL_DIAGNOSTIC"
                    or obs.get("duplicates") or len(obs.get("records", [])) != 1):
                self.invalidate("TAG_UNAVAILABLE", stamp)
                self.last_label = None
                return
            item = obs["records"][0]
            label = (obs["camera_id"], obs["frame_id"], item["family"], item["id"])
            if self.last_label is not None and label != self.last_label:
                # A screen code is an observed label, never permanent identity.
                self.invalidate("OBSERVED_TAG_CHANGED", stamp-1)
            self.last_label = label
        else:
            if obs.get("reason") != "COLOR_CANDIDATES" or len(obs.get("boxes", [])) != 1:
                self.invalidate("LED_UNAVAILABLE", stamp)
                self.last_led = None
                return
            label = (obs["frame_id"], obs["boxes"][0]["color"])
            if self.last_led is not None and label != self.last_led:
                self.invalidate("OBSERVED_COLOR_CHANGED", stamp-1)
            self.last_led = label
        if stamp <= self.barrier or stamp <= self.last_output:
            return
        cache = self.tags if source == "tag" else self.leds
        cache[stamp] = obs
        while len(cache) > 256:
            cache.popitem(last=False)
        if stamp in self.tags and stamp in self.leds:
            result = associate(self.tags.pop(stamp), self.leds.pop(stamp), now, self.ttl)
            if result["valid"]:
                self.emit(self.consensus.observe(result, now))
                # Even unconfirmed pairs are consumed exactly once.
                self.barrier = max(self.barrier, stamp)
            else:
                self.invalidate(result["reason"], stamp)

    def tick(self):
        now = self.get_clock().now().nanoseconds
        state = self.consensus.current(now)
        if state["reason"] in ("CLOCK_REVERSED", "PAIR_EXPIRED") and state["reason"] != self.last_reason:
            self.invalidate(state["reason"], self.consensus.last_stamp)
        elif self.live and not state["valid"]:
            self.invalidate(state["reason"], self.last_output)
        for cache in (self.tags, self.leds):
            for stamp in list(cache):
                if not 0 <= now-stamp < self.ttl:
                    del cache[stamp]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("tag", "led", "output"):
        p.add_argument("--"+name, required=True)
    p.add_argument("--ttl-ms", type=int, default=300)
    p.add_argument("--min-frames", type=int, default=3)
    p.add_argument("--min-span-ms", type=int, default=100)
    p.add_argument("--max-gap-ms", type=int, default=180)
    p.add_argument("--verified-same-pixel-grid", action="store_true",
                   help="only after verifying both producers use the exact same image stage")
    args = p.parse_args(remove_ros_args(args=sys.argv)[1:])
    if (not args.verified_same_pixel_grid or not 0 < args.ttl_ms <= 1000
            or not all(x.startswith("/br/diagnostics/") for x in (args.tag,args.led,args.output))
            or len({args.tag,args.led,args.output}) != 3
            or not 2 <= args.min_frames <= 255
            or not 0 < args.min_span_ms < args.ttl_ms
            or not 0 < args.max_gap_ms < args.ttl_ms):
        p.error("verified same pixel grid, distinct local diagnostic topics and valid TTL required")
    rclpy.init()
    node = PanelNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
