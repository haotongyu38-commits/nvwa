#!/usr/bin/env python3
import cv2
import numpy as np
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from nvwa_interfaces.msg import StoneDetection, StoneDetectionArray
from stone_inference import StoneModel, StoneModelUnavailable


class StoneNode(Node):
    def __init__(self):
        super().__init__('stone_detector')
        param = lambda name, default: self.declare_parameter(name, default).value
        self.camera = param('camera_id', 'head')
        topic = param('image_topic', '/nuwa/camera_head/rgb')
        self.confidence = param('confidence', 0.5)
        self.max_infer_hz = float(param('max_infer_hz', 3.0))
        if not (0.2 <= self.max_infer_hz <= 15.0):
            raise ValueError('max_infer_hz must be in [0.2,15]')
        self.next_infer_at = 0.0
        path, digest = param('model_path', ''), param('model_sha256', '')
        backend = param('backend', 'cpu')
        self.model = None
        self.model_error = ''
        try:
            self.model = StoneModel(path, digest, backend)
            self.get_logger().info(
                f'STONE_MODEL_READY backend={self.model.provider} sha256={self.model.digest[:16]} '
                f'load={self.model.load_ms:.0f}ms input={self.model.width}x{self.model.height}')
        except StoneModelUnavailable as exc:
            # 原因码原样保留：MODEL_FILE_MISSING / ONNXRUNTIME_MISSING / MODEL_SHA_MISMATCH /
            # BACKEND_UNAVAILABLE / MODEL_LAYOUT_UNSUPPORTED / MODEL_CLASS_MISMATCH
            self.model_error = str(exc)
            self.get_logger().error(f'STONE_MODEL_NOT_READY: {self.model_error}')
        except Exception as exc:
            self.model_error = 'MODEL_LOAD_FAILED: ' + str(exc)
            self.get_logger().error(f'STONE_MODEL_NOT_READY: {self.model_error}')
        self.infer_ms = []
        self.pub = self.create_publisher(StoneDetectionArray, '/nuwa/vision/stone/detections', 1)
        # 推理耗时单独统计：只报模型 p50/p95 会漏掉 ROS 传输、深度配对与几何拟合。
        self.create_timer(10.0, self.report_timing)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(Image, topic, self.detect, qos)

    def report_timing(self):
        if not self.infer_ms:
            return
        values = sorted(self.infer_ms[-200:])
        p50 = values[len(values) // 2]
        p95 = values[min(len(values) - 1, int(len(values) * 0.95))]
        self.get_logger().info(
            f'STONE_INFER ms p50={p50:.1f} p95={p95:.1f} max={values[-1]:.1f} n={len(values)}')
        self.infer_ms = self.infer_ms[-200:]

    def detect(self, msg):
        # CPU/GPU inference remains in its own node and cannot starve RGB-D receiver.
        current = time.monotonic()
        if current < self.next_infer_at:
            return
        self.next_infer_at = current + 1.0 / self.max_infer_hz
        out = StoneDetectionArray()
        out.header, out.camera_id = msg.header, self.camera
        out.width, out.height = msg.width, msg.height
        # 模型不可用时**必须**报模型原因，不能报 NO_DETECTION ——
        # 后者会被理解成"场上看不到五色石"，把部署问题伪装成感知问题。
        out.reason = 'STONE_MODEL_NOT_READY: ' + self.model_error if self.model is None else ''
        if self.model is not None:
            out.model_id = self.model.digest
            try:
                channels = {'rgb8': 3, 'bgr8': 3, 'bgra8': 4, 'rgba8': 4}[msg.encoding]
                if msg.step < msg.width * channels:
                    raise ValueError('INVALID_STEP')
                image = np.ndarray((msg.height, msg.width, channels), dtype=np.uint8,
                                   buffer=msg.data, strides=(msg.step, channels, 1))
                codes = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR,
                         'bgra8': cv2.COLOR_BGRA2BGR}
                if msg.encoding in codes:
                    image = cv2.cvtColor(image, codes[msg.encoding])
                for i, (score, box) in enumerate(self.model.detect(image, self.confidence)):
                    out.items.append(StoneDetection(detection_id=i, class_id=0,
                                     confidence=score, bbox_xyxy=box, model_id=out.model_id))
                out.reason = 'OK' if out.items else 'NO_DETECTION'
                self.infer_ms.append(self.model.last_infer_ms)
            except Exception as exc:
                out.items.clear()
                out.reason = 'INFERENCE_ERROR'
                self.get_logger().error(str(exc), throttle_duration_sec=5)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = StoneNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
