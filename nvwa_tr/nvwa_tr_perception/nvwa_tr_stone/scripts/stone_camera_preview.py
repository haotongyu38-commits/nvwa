#!/usr/bin/env python3
"""Read-only, camera-frame 3D stone preview. Never publishes StoneObservation.

Consumes detections, registered depth, CameraInfo. No odometry, TF, motor
commands, robot-frame facts, or unverified grasp readiness. Invalid data always
produces valid=false and a reason, never a stale center.
"""
import json
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from nvwa_interfaces.msg import StoneDetectionArray
from stone_preview_geometry import fit_sphere, extract_surface


def stamp_s(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def depth_as_meters(msg):
    if msg.encoding == '16UC1':
        dtype, scale, byte_width = np.uint16, 0.001, 2
    elif msg.encoding == '32FC1':
        dtype, scale, byte_width = np.float32, 1.0, 4
    else:
        raise ValueError('DEPTH_ENCODING_UNSUPPORTED:' + msg.encoding)
    if msg.step < msg.width * byte_width or msg.step % byte_width:
        raise ValueError('DEPTH_STEP_INVALID')
    data = np.frombuffer(msg.data, dtype=dtype)
    rows = msg.step // byte_width
    if data.size < msg.height * rows:
        raise ValueError('DEPTH_BUFFER_SHORT')
    out = data[:msg.height*rows].reshape(msg.height, rows)[:, :msg.width]
    if msg.is_bigendian:
        out = out.byteswap()
    return np.asarray(out, dtype=np.float32) * scale


class StoneCameraPreview(Node):
    def __init__(self):
        super().__init__('stone_camera_preview')
        g = lambda n, default: self.declare_parameter(n, default).value
        self.tolerance = float(g('sync_tolerance_s', .060))
        self.max_age = float(g('max_age_s', .50))
        self.depth_history = deque(maxlen=20)
        self.info = None
        self.pub = self.create_publisher(String, '/nuwa/vision/stone/camera_preview', 10)
        q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub_depth = self.create_subscription(Image, g('depth_topic', '/depth_to_rgb/image_raw'),
                                                   self.on_depth, q)
        self.sub_info = self.create_subscription(CameraInfo, g('info_topic', '/rgb/camera_info'),
                                                 self.on_info, q)
        self.sub_det = self.create_subscription(StoneDetectionArray,
                                                '/nuwa/vision/stone/detections',
                                                self.on_detection, 10)
        self.get_logger().info('STONE_CAMERA_PREVIEW: read-only optical-frame; no grasp facts')

    def on_depth(self, msg):
        self.depth_history.append(msg)

    def on_info(self, msg):
        self.info = msg

    def publish(self, payload):
        out = String()
        out.data = json.dumps(payload, separators=(',', ':'), allow_nan=False)
        self.pub.publish(out)

    def on_detection(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = stamp_s(msg.header)
        out = {'valid': False, 'reason': 'NOT_EVALUATED', 'source': 'CAMERA_ONLY',
               'grasp_ready': False, 'camera_id': msg.camera_id,
               'frame_id': msg.header.frame_id,
               'stamp_sec': msg.header.stamp.sec, 'stamp_nanosec': msg.header.stamp.nanosec,
               'detections': [], 'positions_are_robot_frame': False}
        if msg.reason != 'OK':
            out['reason'] = msg.reason or 'DETECTION_NOT_READY'
            self.publish(out)
            return
        if not self.depth_history:
            out['reason'] = 'NO_DEPTH'
            self.publish(out); return
        if not self.info:
            out['reason'] = 'NO_CAMERA_INFO'
            self.publish(out); return
        if stamp <= 0 or now < stamp - .05 or now - stamp > self.max_age:
            out['reason'] = 'STALE_RGB'
            self.publish(out); return
        info = self.info
        if (now - stamp_s(info.header) > 2.0 or
                info.header.frame_id != msg.header.frame_id or
                info.width != msg.width or info.height != msg.height):
            out['reason'] = 'CAMERA_INFO_FRAME_OR_SIZE_MISMATCH'
            self.publish(out); return
        if (info.distortion_model not in ('', 'plumb_bob', 'rational_polynomial') or
                len(info.d) not in (0, 4, 5, 8)):
            out['reason'] = 'UNSUPPORTED_DISTORTION_MODEL'
            self.publish(out); return
        if info.k[0] <= 0 or info.k[4] <= 0 or not all(math.isfinite(k) for k in info.k):
            out['reason'] = 'INVALID_INTRINSICS'
            self.publish(out); return
        depth = min(self.depth_history, key=lambda d: abs(stamp_s(d.header)-stamp))
        offset = abs(stamp_s(depth.header) - stamp)
        if (depth.header.frame_id != msg.header.frame_id or depth.width != msg.width or
                depth.height != msg.height or offset > self.tolerance + 1e-9):
            out['reason'] = 'RGBD_UNSYNCED'
            self.publish(out); return
        try:
            meters = depth_as_meters(depth)
        except (ValueError, TypeError) as error:
            out['reason'] = str(error)
            self.publish(out); return
        for det in msg.items:
            result = {'detection_id': int(det.detection_id),
                      'bbox_xyxy': [float(x) for x in det.bbox_xyxy],
                      'confidence': float(det.confidence), 'valid': False}
            if det.class_id != 0:
                result['reason'] = 'INVALID_CLASS'
                out['detections'].append(result); continue
            try:
                pts = extract_surface(meters, det.bbox_xyxy, info.k[0], info.k[4],
                                      info.k[2], info.k[5], distortion=info.d)
                fit = fit_sphere(pts)
                if fit.get('valid'):
                    # Projected V3 radius must agree with YOLO bbox geometry.
                    x0, y0, x1, y1 = det.bbox_xyxy
                    rx, ry = (x1-x0)/2, (y1-y0)/2
                    center = fit['center_m']
                    pred_rx = info.k[0] * fit['assumed_radius_m'] / center[2]
                    pred_ry = info.k[4] * fit['assumed_radius_m'] / center[2]
                    px = info.k[0] * center[0] / center[2] + info.k[2]
                    py = info.k[4] * center[1] / center[2] + info.k[5]
                    if (rx <= 0 or ry <= 0 or not .55 <= pred_rx/rx <= 1.55 or
                            not .55 <= pred_ry/ry <= 1.55 or
                            abs(px - (x0+x1)/2) > .5*rx or
                            abs(py - (y0+y1)/2) > .5*ry):
                        fit = {'valid': False, 'reason': 'DETECTION_GEOMETRY_DISAGREE'}
                result.update(fit)
            except (ValueError, TypeError, np.linalg.LinAlgError) as error:
                result['reason'] = 'SPHERE_FIT_ERROR:' + str(error)
            out['detections'].append(result)
        out['valid'] = any(d.get('valid', False) for d in out['detections'])
        out['reason'] = 'CAMERA_ONLY_POSITION_CANDIDATE' if out['valid'] else 'NO_VALID_SPHERE'
        out['rgb_depth_delta_ms'] = offset * 1000.0
        # The sphere center uses nominal V3 radius, not independently measured radius.
        out['radius_source'] = 'V3_NOMINAL_DIAMETER_210MM'
        self.publish(out)


def main():
    rclpy.init()
    node = StoneCameraPreview()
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
