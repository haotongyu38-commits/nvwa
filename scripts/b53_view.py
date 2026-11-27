"""Single-window, dual-panel GUI: smooth live preview + exact-frame Pose/Seg result."""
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
LIVE_TOPIC = "/br/wrist/color/image_raw"
PAIRED_TOPIC = "/br/vision/debug/image"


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
        self.live_images = OrderedDict()
        self.paired_images = OrderedDict()
        self.poses = OrderedDict()
        self.segs = OrderedDict()
        self.status = OrderedDict()
        self.stats = {}
        self.last_live_arrival = 0.0
        self.last_log = 0.0
        self.create_subscription(Image, LIVE_TOPIC, self.live_image, qos_profile_sensor_data)
        self.create_subscription(Image, PAIRED_TOPIC, self.paired_image, qos_profile_sensor_data)
        self.create_subscription(CuboidKeypoints, "/br/vision/cuboid_keypoints", self.pose, 10)
        self.create_subscription(
            DiagnosticArray, "/br/diagnostics/cuboid_frame_status", self.frame, 10
        )
        self.create_subscription(
            DiagnosticArray, "/br/diagnostics/box_pipeline_stats", self.pipeline_stats, 1
        )
        self.create_subscription(DiagnosticArray, "/br/diagnostics/seg_frame", self.seg, 1)

    @staticmethod
    def image_view(msg):
        if msg.encoding not in ("rgb8", "bgr8") or msg.step < msg.width * 3:
            return None
        if len(msg.data) < msg.step * msg.height:
            return None
        # Keep msg alive with the cache entry; no full-frame memcpy in callback.
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        return buf.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(
            msg.height, msg.width, 3
        )

    def live_image(self, msg):
        view = self.image_view(msg)
        if view is None:
            return
        with self.lock:
            put(self.live_images, key(msg.header), (time.monotonic(), msg, view))
            self.last_live_arrival = time.monotonic()

    def paired_image(self, msg):
        view = self.image_view(msg)
        if view is None:
            return
        with self.lock:
            put(self.paired_images, key(msg.header), (time.monotonic(), msg, view))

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
            if not self.live_images:
                return None
            live_k, live = next(reversed(self.live_images.items()))
            paired_candidates = [
                (k, v) for k, v in self.paired_images.items()
                if now - v[0] >= 0.075
            ]
            if paired_candidates:
                paired_k, paired = paired_candidates[-1]
                paired_data = (
                    paired_k, paired[1], paired[2],
                    dict(self.poses.get(paired_k, {})),
                    self.segs.get(paired_k, []),
                    self.status.get(paired_k, ("POSE PENDING", {}))[0],
                )
            else:
                paired_data = None
            return (
                live[1], live[2], paired_data, dict(self.stats),
                now - self.last_live_arrival,
            )

    @staticmethod
    def to_bgr(msg, view):
        return cv2.cvtColor(view, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else view.copy()

    def render_paired(self, paired_data):
        if paired_data is None:
            canvas = np.zeros((360, 640, 3), dtype=np.uint8)
            cv2.putText(canvas, "WAITING FOR PAIRED POSE + SEG",
                        (22, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 180, 255), 2)
            return canvas, "Pose pending | Seg pending"

        _, msg, view, poses, seg_statuses, pose_status = paired_data
        image = self.to_bgr(msg, view)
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
                    selected = mask != 0
                    image[selected] = (
                        image[selected].astype(np.uint16) * 6 // 10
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

        # Fit each panel to 640x360; all coordinates were drawn on the original grid.
        panel = cv2.resize(image, (640, 360), interpolation=cv2.INTER_AREA)
        return panel, f"Pose {len(poses)} | Mask {mask_count} | {pose_status} | {seg_status}"

    def draw(self):
        snap = self.snapshot()
        if snap is None or snap[4] > 1.0:
            canvas = np.zeros((360, 1280, 3), dtype=np.uint8)
            cv2.putText(canvas, "WAITING FOR LIVE D455", (30, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 180, 255), 2)
            cv2.imshow("B53 TensorRT | Live + Paired Pose/Seg", canvas)
            return

        live_msg, live_view, paired_data, stats, _ = snap
        live = self.to_bgr(live_msg, live_view)
        live_panel = cv2.resize(live, (640, 360), interpolation=cv2.INTER_AREA)
        paired_panel, result_line = self.render_paired(paired_data)
        canvas = np.hstack((live_panel, paired_panel))
        cv2.rectangle(canvas, (0, 0), (640, 31), (0, 0, 0), -1)
        cv2.rectangle(canvas, (640, 0), (1280, 31), (0, 0, 0), -1)
        cv2.putText(canvas, "LIVE CAMERA", (12, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 1)
        cv2.putText(canvas, "PAIRED POSE + SEG (EXACT FRAME)", (652, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1)
        cv2.rectangle(canvas, (0, 332), (1280, 360), (0, 0, 0), -1)
        line = (
            f"Camera {float(stats.get('camera_input_fps', 0)):.1f} FPS | "
            f"Dispatch {float(stats.get('paired_dispatch_fps', 0)):.1f} FPS | "
            f"Pose {float(stats.get('pose_completed_fps', 0)):.1f} FPS | "
            f"Seg {float(stats.get('seg_completed_fps', 0)):.1f} FPS | "
            f"PreP95 {float(stats.get('preprocess_p95_ms', 0)):.1f}ms | "
            f"PoseP95 {float(stats.get('pose_wall_p95_ms', 0)):.1f}ms | "
            f"SegP95 {float(stats.get('seg_wall_p95_ms', 0)):.1f}ms | "
            f"GPU {float(stats.get('pose_gpu_ms', 0)):.1f}/{float(stats.get('seg_gpu_ms', 0)):.1f}ms"
        )
        cv2.putText(canvas, result_line[:95], (650, 327),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
        cv2.putText(canvas, line, (10, 352),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.40, (200, 230, 255), 1)
        cv2.imshow("B53 TensorRT | Live + Paired Pose/Seg", canvas)

        now = time.monotonic()
        if now - self.last_log >= 1.0:
            self.last_log = now
            print(result_line + " | " + line, flush=True)


def main():
    rclpy.init()
    node = View()
    cv2.namedWindow("B53 TensorRT | Live + Paired Pose/Seg", cv2.WINDOW_NORMAL)
    executor = MultiThreadedExecutor(num_threads=3)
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
