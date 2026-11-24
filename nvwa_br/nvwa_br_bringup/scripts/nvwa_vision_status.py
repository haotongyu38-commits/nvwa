#!/usr/bin/env python3
"""Read-only unified status for the existing single MEIC debug window.

No actuation, no TF inference, no last-valid-pose reuse. Status is diagnostic
only and expires with wall clock. Full evidence remains on original topics.
"""
import json
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from nvwa_interfaces.msg import StoneDetectionArray, StoneObservationArray


class UnifiedVisionStatus(Node):
    def __init__(self):
        super().__init__('nvwa_vision_status')
        self.ttl = float(self.declare_parameter('status_ttl_s', 0.75).value)
        self.logo_enabled = bool(self.declare_parameter('logo_enabled', False).value)
        self.stone_enabled = bool(self.declare_parameter('stone_enabled', False).value)
        self.camera_only = bool(self.declare_parameter('camera_only_preview', True).value)
        self.state = {}
        self.subs = [
            self.create_subscription(String, '/logo_pnp/results', self.logo_results, 10),
            self.create_subscription(PoseStamped, '/nuwa/logo/pose', self.logo_pose, 10),
            self.create_subscription(StoneDetectionArray, '/nuwa/vision/stone/detections',
                                     self.stone_detection, 10),
            self.create_subscription(String, '/nuwa/vision/stone/camera_preview',
                                     self.stone_preview, 10),
            self.create_subscription(StoneObservationArray, '/nuwa/vision/stone/observations',
                                     self.stone_observation, 10),
        ]
        self.pub = self.create_publisher(String, '/nuwa/vision/debug/unified_status', 10)
        self.create_timer(.20, self.tick)

    def set(self, field, value):
        self.state[field] = (time.monotonic(), value)

    def logo_results(self, msg):
        try:
            j = json.loads(msg.data)
            det = j.get('result', {}).get('detections', [])
            n = len(det) if isinstance(det, list) else 0
            self.set('logo_2d', 'LOGO: %s detections' % n)
        except (ValueError, TypeError, AttributeError):
            self.set('logo_2d', 'LOGO: BAD_RESULTS_JSON')

    def logo_pose(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        if stamp <= 0 or now < stamp - .05 or now - stamp > .25:
            self.set('logo_3d', 'LOGO: STALE_CAMERA_POSE')
            return
        p = msg.pose.position
        if all(math.isfinite(v) for v in [p.x, p.y, p.z]) and p.z > 0:
            self.set('logo_3d', 'LOGO PnP camera: xyz=(%.3f,%.3f,%.3f)m d=%.3fm' %
                     (p.x, p.y, p.z, math.sqrt(p.x*p.x+p.y*p.y+p.z*p.z)))
        else:
            self.set('logo_3d', 'LOGO: POSE_INVALID')

    def stone_detection(self, msg):
        self.set('stone_2d', 'STONE detect: %d / %s' % (len(msg.items), msg.reason))

    def stone_preview(self, msg):
        try:
            j = json.loads(msg.data)
            hits = [x for x in j.get('detections', []) if x.get('valid')]
            if hits:
                best = max(hits, key=lambda x: x.get('confidence', 0))
                x, y, z = best['center_m']
                self.set('stone_3d', 'STONE camera preview: xyz=(%.3f,%.3f,%.3f)m' %
                         (x,y,z))
            else:
                self.set('stone_3d', 'STONE camera: %s' % j.get('reason', 'UNKNOWN'))
        except (ValueError, TypeError, AttributeError, KeyError):
            self.set('stone_3d', 'STONE camera: BAD_PREVIEW_JSON')

    def stone_observation(self, msg):
        good = [x for x in msg.items if x.pose_valid]
        if good:
            x = good[0]
            self.set('stone_robot', 'STONE robot: xyz=(%.3f,%.3f,%.3f)m grasp=%s' %
                     (x.center.x, x.center.y, x.center.z, str(x.grasp_ready)))
        else:
            self.set('stone_robot', 'STONE robot: %s' % msg.reason)

    def recent(self, key, default):
        item = self.state.get(key)
        if item and time.monotonic() - item[0] <= self.ttl:
            return item[1]
        return default

    def tick(self):
        lines = []
        if self.logo_enabled:
            lines.append(self.recent('logo_2d', 'LOGO: WAITING'))
            lines.append(self.recent('logo_3d', 'LOGO PnP: NO_FRESH_CAMERA_POSE'))
        if self.stone_enabled:
            lines.append(self.recent('stone_2d', 'STONE: WAITING'))
            lines.append(self.recent('stone_3d' if self.camera_only else 'stone_robot',
                                     'STONE3D: NO_FRESH_POSITION'))
        if self.camera_only:
            lines.append('CAMERA_ONLY: NOT_ROBOT_GRASP_FACTS')
        msg = String()
        msg.data = '\n'.join(lines) or 'ALL_OPTIONAL_MODULES_DISABLED'
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = UnifiedVisionStatus()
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
