"""Low-overhead GUI for the paired C++ TensorRT Box pipeline."""
import time
import threading
from collections import OrderedDict

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import Image
from diagnostic_msgs.msg import DiagnosticArray
from nvwa_interfaces.msg import CuboidKeypoints

NAMES = ["block350_red", "block350_blue", "top200"]
IMAGE_TOPIC = "/br/vision/debug/image"


def key(header):
    return (header.frame_id, header.stamp.sec, header.stamp.nanosec)


def fields(status):
    return {item.key: item.value for item in status.values}


def put(cache, k, value, limit=8):
    cache[k] = value
    cache.move_to_end(k)
    while len(cache) > limit:
        cache.popitem(last=False)


def decode_rle(runs, width, height):
    """Vectorized decode of start:length runs into the original image grid."""
    flat_size = width * height
    mask = np.zeros(flat_size, dtype=np.uint8)
    if not runs:
        return mask.reshape(height, width)
    values = np.fromstring(runs.replace(":", ","), sep=",", dtype=np.int64)
    if values.size == 0 or values.size % 2:
        return mask.reshape(height, width)
    pairs = values.reshape(-1, 2)
    starts, lengths = pairs[:, 0], pairs[:, 1]
    if np.any(starts < 0) or np.any(lengths <= 0) or np.any(starts + lengths > flat_size):
        return mask.reshape(height, width)
    total = int(lengths.sum())
    if total <= 0 or total > flat_size:
        return mask.reshape(height, width)
    run_bases = np.cumsum(lengths) - lengths
    offsets = np.arange(total, dtype=np.int64) - np.repeat(run_bases, lengths)
    indices = np.repeat(starts, lengths) + offsets
    mask[indices] = 1
    return mask.reshape(height, width)


class View(Node):
    def __init__(self):
        super().__init__("b53_camera_view")
        self.lock = threading.Lock()
        self.images = OrderedDict()
        self.poses = OrderedDict()
        self.segs = OrderedDict()
        self.status = OrderedDict()
        self.stats = {}
        self.last_image_arrival = 0.0
        self.last_rendered = None
        self.last_log = 0.0
        self.create_subscription(Image, IMAGE_TOPIC, self.image, qos_profile_sensor_data)
        self.create_subscription(CuboidKeypoints, "/br/vision/cuboid_keypoints", self.pose, 10)
        self.create_subscription(
            DiagnosticArray, "/br/diagnostics/cuboid_frame_status", self.frame, 10
        )
        self.create_subscription(
            DiagnosticArray, "/br/diagnostics/box_pipeline_stats", self.pipeline_stats, 1
        )
        self.create_subscription(DiagnosticArray, "/br/diagnostics/seg_frame", self.seg, 1)

    def image(self, msg):
        if msg.encoding not in ("rgb8", "bgr8") or msg.step < msg.width * 3:
            return
        if len(msg.data) < msg.step * msg.height:
            return
        # Keep the ROS message alive; the NumPy view avoids an extra full-frame copy.
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        view = buf.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(
            msg.height, msg.width, 3
        )
        with self.lock:
            put(self.images, key(msg.header), (time.monotonic(), msg, view))
            self.last_image_arrival = time.monotonic()

    def pose(self, msg):
        k = key(msg.header)
        with self.lock:
            detections = self.poses.get(k, {})
            detections[msg.detection_index] = msg
            put(self.poses, k, detections)

    def frame(self, msg):
        if not msg.status:
            return
        with self.lock:
            put(self.status, key(msg.header), (msg.status[0].message, fields(msg.status[0])))

    def seg(self, msg):
        if not msg.status:
            return
        with self.lock:
            put(self.segs, key(msg.header), msg.status)

    def pipeline_stats(self, msg):
        if not msg.status:
            return
        with self.lock:
            self.stats = fields(msg.status[0])

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            if not self.images:
                return None
            eligible = [
                (k, v) for k, v in self.images.items()
                if now - v[0] >= 0.075
            ]
            k, value = eligible[-1] if eligible else next(reversed(self.images.items()))
            return (
                k, value[0], value[1], value[2],
                dict(self.poses.get(k, {})),
                self.segs.get(k, []),
                self.status.get(k, ("POSE PENDING", {}))[0],
                dict(self.stats),
            )

    def draw(self):
        snap = self.snapshot()
        now = time.monotonic()
        if snap is None or now - self.last_image_arrival > 1.0:
            canvas = np.zeros((480, 800, 3), dtype=np.uint8)
            cv2.putText(canvas, "WAITING FOR PAIRED PIPELINE", (24, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 180, 255), 2)
            cv2.imshow("B53 TensorRT Pose + Seg", canvas)
            return

        k, arrival, msg, frame, poses, seg_statuses, pose_status, stats = snap
        image = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else frame.copy()
        h, w = image.shape[:2]
        seg_status = "SEG PENDING"
        mask_count = 0

        if seg_statuses:
            summary = fields(seg_statuses[0])
            seg_status = seg_statuses[0].message
            if summary.get("width") == str(w) and summary.get("height") == str(h):
                for status in seg_statuses[1:]:
                    data = fields(status)
                    mask = decode_rle(data.get("mask_runs", ""), w, h)
                    if not np.any(mask):
                        continue
                    image[mask != 0] = (
                        image[mask != 0].astype(np.uint16) * 6 // 10
                        + np.array([50, 180, 50], dtype=np.uint16) * 4 // 10
                    ).astype(np.uint8)
                    mask_count += 1

        for detection in poses.values():
            x = int(detection.bbox.x_offset)
            y = int(detection.bbox.y_offset)
            bw = int(detection.bbox.width)
            bh = int(detection.bbox.height)
            x2, y2 = min(w - 1, x + bw), min(h - 1, y + bh)
            x, y = max(0, x), max(0, y)
            name = NAMES[detection.class_id] if detection.class_id < len(NAMES) else str(detection.class_id)
            cv2.rectangle(image, (x, y), (x2, y2), (0, 220, 255), 2)
            cv2.putText(image, f"{name} {detection.confidence:.2f}",
                        (x, max(20, y - 6)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 220, 255), 2)
            for index, (point, confidence) in enumerate(
                zip(detection.keypoints, detection.keypoint_confidence)
            ):
                if not np.isfinite([point.x, point.y, confidence]).all():
                    continue
                if not (0 <= point.x < w and 0 <= point.y < h):
                    continue
                xy = (int(point.x), int(point.y))
                color = (0, 255, 0) if confidence >= 0.5 else (0, 120, 255)
                cv2.circle(image, xy, 5, color, -1 if confidence >= 0.5 else 1)
                cv2.putText(image, f"{index}:{confidence:.2f}", (xy[0] + 5, xy[1] - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1)

        line1 = (
            f"Pose {len(poses)} | Mask {mask_count} | "
            f"{pose_status} | {seg_status}"
        )
        line2 = (
            f"Camera {float(stats.get('camera_input_fps', 0)):.1f} FPS  "
            f"Paired {float(stats.get('paired_inference_fps', 0)):.1f} FPS  "
            f"Pre {float(stats.get('preprocess_ms', 0)):.1f}ms  "
            f"Pose GPU {float(stats.get('pose_gpu_ms', 0)):.1f}ms  "
            f"Seg GPU {float(stats.get('seg_gpu_ms', 0)):.1f}ms"
        )
        cv2.rectangle(image, (0, 0), (w, 56), (0, 0, 0), -1)
        cv2.putText(image, line1, (10, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.putText(image, line2, (10, 47), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (200, 230, 255), 1)
        cv2.imshow("B53 TensorRT Pose + Seg", image)

        if now - self.last_log >= 1.0:
            self.last_log = now
            print(line1 + " | " + line2, flush=True)


def main():
    rclpy.init()
    node = View()
    cv2.namedWindow("B53 TensorRT Pose + Seg", cv2.WINDOW_NORMAL)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        while rclpy.ok():
            node.draw()
            if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                break
            time.sleep(0.002)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
