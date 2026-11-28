#!/usr/bin/env python3
"""Read-only diagnostic consumer for Isaac ROS native AprilTagDetectionArray.

No CSV mapping, commands or TF publication. Native corners are not reordered.
Until native corner convention and actual intrinsics are verified, they are
pixel evidence only, not a BR/TR pose or grasp authorization.
"""
import argparse
import json
import math
import sys
from collections import OrderedDict

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from isaac_ros_apriltag_interfaces.msg import AprilTagDetectionArray
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String


def ns(header):
    return header.stamp.sec * 1000000000 + header.stamp.nanosec


def inspect_native(message, width, height, family, allowed_ids):
    records = {}
    duplicates = set()
    for item in message.detections:
        if str(item.family) != family or int(item.id) not in allowed_ids:
            continue
        tag_id = int(item.id)
        if tag_id in records:
            duplicates.add(tag_id)
        points = np.array([[p.x, p.y] for p in item.corners], dtype=np.float32)
        center = np.array([item.center.x, item.center.y])
        if (points.shape != (4, 2) or not np.isfinite(points).all()
                or not np.isfinite(center).all()
                or np.any(points < 1) or np.any(points[:, 0] >= width - 1)
                or np.any(points[:, 1] >= height - 1)
                or not cv2.isContourConvex(points) or abs(cv2.contourArea(points)) < 16
                or cv2.pointPolygonTest(points, tuple(center.astype(float)), False) < 0):
            duplicates.add(tag_id)
            continue
        records[tag_id] = dict(family=family, id=tag_id, corners=points.tolist(),
                               center=center.tolist(), hamming=None, decision_margin=None)
    for tag_id in duplicates:
        records.pop(tag_id, None)
    return list(records.values()), sorted(duplicates)


class Observer(Node):
    def __init__(self, args):
        super().__init__('br_isaac_tag_observer_' + args.camera)
        self.args = args
        self.ttl = args.ttl_ms * 1000000
        self.infos = OrderedDict()
        self.last_stamp = 0
        self.live = False
        self.pending = None
        self.pub = self.create_publisher(String, args.output, 10)
        self.info_sub = self.create_subscription(CameraInfo, args.info, self.info,
                                                 qos_profile_sensor_data)
        self.tag_sub = self.create_subscription(AprilTagDetectionArray, args.detections,
                                                self.tags, qos_profile_sensor_data)
        self.timer = self.create_timer(.02, self.tick)

    def emit(self, stamp, reason, records=(), duplicates=()):
        message = String()
        message.data = json.dumps(dict(diagnostic_only=True, camera_id=self.args.camera,
                                       frame_id=self.args.frame, stamp_ns=stamp,
                                       reason=reason, records=list(records),
                                       image_width=self.args.width, image_height=self.args.height,
                                       duplicates=list(duplicates)), allow_nan=False)
        self.pub.publish(message)
        self.live = bool(records)

    def info(self, msg):
        stamp = ns(msg.header)
        now = self.get_clock().now().nanoseconds
        if (msg.header.frame_id != self.args.frame or stamp <= 0
                or not 0 <= now - stamp < self.ttl
                or msg.width != self.args.width or msg.height != self.args.height
                or msg.distortion_model not in ('plumb_bob', 'rational_polynomial')
                or not all(math.isfinite(x) for x in (*msg.k, *msg.d))
                or msg.k[0] <= 0 or msg.k[4] <= 0 or len(msg.d) not in (4, 5, 8, 12, 14)):
            self.infos.clear()
            self.pending = None
            self.emit(self.last_stamp, 'INVALID_CAMERA_INFO')
            return
        self.infos[stamp] = msg
        while len(self.infos) > 64:
            self.infos.popitem(last=False)
        self.match()

    def tags(self, msg):
        stamp = ns(msg.header)
        now = self.get_clock().now().nanoseconds
        if (msg.header.frame_id != self.args.frame or stamp <= self.last_stamp
                or stamp <= 0 or not 0 <= now - stamp < self.ttl):
            self.pending = None
            self.emit(stamp, 'WRONG_FRAME_OR_STAMP')
            return
        self.last_stamp = stamp
        self.pending = msg
        # A negative frame invalidates immediately even if info arrives late.
        if not msg.detections:
            self.pending = None
            self.emit(stamp, 'NO_TAG')
            return
        if stamp not in self.infos:
            self.emit(stamp, 'WAITING_EXACT_CAMERA_INFO')
        self.match()

    def match(self):
        if self.pending is None:
            return
        stamp = ns(self.pending.header)
        if stamp not in self.infos:
            return
        now = self.get_clock().now().nanoseconds
        if not 0 <= now - stamp < self.ttl:
            self.pending = None
            self.emit(stamp, 'EXPIRED')
            return
        info = self.infos[stamp]
        try:
            records, duplicates = inspect_native(self.pending, info.width, info.height,
                                                self.args.family, self.args.ids)
            self.emit(stamp, 'NATIVE_PIXEL_DIAGNOSTIC' if records else 'NO_UNIQUE_TAG',
                      records, duplicates)
        except (ValueError, TypeError, cv2.error):
            self.emit(stamp, 'INVALID_NATIVE_DETECTION')
        self.pending = None

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if (self.live or self.pending is not None) and not 0 <= now - self.last_stamp < self.ttl:
            self.pending = None
            self.emit(self.last_stamp, 'EXPIRED')
        for stamp in list(self.infos):
            if not 0 <= now - stamp < self.ttl:
                del self.infos[stamp]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('camera', 'frame', 'info', 'detections', 'output', 'family'):
        p.add_argument('--' + name, required=True)
    p.add_argument('--ids', nargs='+', type=int, required=True)
    p.add_argument('--width', type=int, required=True)
    p.add_argument('--height', type=int, required=True)
    p.add_argument('--ttl-ms', type=int, default=300)
    args = p.parse_args(remove_ros_args(args=sys.argv)[1:])
    if (not args.camera.isascii() or not args.camera.isidentifier() or not args.frame
            or not (args.info.startswith('/br/') or args.info in
                    ('/camera_info', '/camera_info_rect', '/camera_info_resized'))
            or not (args.detections.startswith('/br/') or args.detections == '/tag_detections')
            or not args.output.startswith('/br/diagnostics/')
            or min(args.ids) < 0 or min(args.width, args.height) < 3 or args.ttl_ms <= 0):
        p.error('explicit local BR topics, optical frame, allowed IDs and valid sizes required')
    rclpy.init()
    node = Observer(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
