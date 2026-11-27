"""Single-window, dual-panel GUI: smooth live preview + exact-frame Pose/Seg result."""
import os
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
CAMERA_ONLY = os.environ.get("B53_MODE", "box") == "camera"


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
    # Work per run rather than building several arrays proportional to foreground pixels.
    for start, length in pairs:
        mask[int(start):int(start + length)] = 1
    return mask.reshape(height, width)


class View(Node):
    def __init__(self):
        super().__init__("b53_camera_view")
        self.lock = threading.Lock()
        self.live_images = OrderedDict()
        self.poses = OrderedDict()
        self.segs = OrderedDict()
        self.status = OrderedDict()
        self.stats = {}
        self.last_live_arrival = 0.0
        self.last_log = 0.0
        self.received = 0
        self.last_received = 0
        self.viewer_fps = 0.0
        self.live_cache_key = None
        self.live_cache = None
        self.paired_cache_key = None
        self.paired_cache = None
        self.paired_cache_line = ""
        self.paired_cache_arrival = 0.0
        self.create_subscription(Image, LIVE_TOPIC, self.live_image, qos_profile_sensor_data)
        if not CAMERA_ONLY:
            self.create_subscription(CuboidKeypoints, "/br/vision/cuboid_keypoints", self.pose, 10)
            self.create_subscription(
                DiagnosticArray, "/br/diagnostics/cuboid_frame_status", self.frame, 10)
            self.create_subscription(
                DiagnosticArray, "/br/diagnostics/box_pipeline_stats", self.pipeline_stats, 1)
            self.create_subscription(
                DiagnosticArray, "/br/diagnostics/seg_frame", self.seg, 1)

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
            put(self.live_images, key(msg.header), (time.monotonic(), msg, view), 24)
            self.last_live_arrival = time.monotonic()
            self.received += 1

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
            paired_data = None
            for k, frame in reversed(self.live_images.items()):
                if k not in self.status or k not in self.segs:
                    continue
                reason, values = self.status[k]
                detections = self.poses.get(k, {})
                expected = int(values.get("detection_count", 0))
                if expected != len(detections):
                    continue
                paired_data = (k, frame[1], frame[2], dict(detections),
                               self.segs[k], reason, frame[0])
                break
            if now - self.last_log >= 1.0:
                elapsed = now - self.last_log if self.last_log else 1.0
                self.viewer_fps = (self.received-self.last_received)/elapsed
                self.last_received = self.received
            return (live_k, live[1], live[2], paired_data, dict(self.stats),
                    now-self.last_live_arrival, self.viewer_fps)

    @staticmethod
    def to_bgr(msg, view):
        return cv2.cvtColor(view, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else view.copy()

    def render_paired(self, paired_data):
        if paired_data is None:
            if self.paired_cache is not None:
                return self.paired_cache, self.paired_cache_line
            canvas = np.zeros((360, 640, 3), dtype=np.uint8)
            cv2.putText(canvas, "WAITING FOR PAIRED POSE + SEG",
                        (22, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 180, 255), 2)
            return canvas, "Pose pending | Seg pending"

        k, msg, view, poses, seg_statuses, pose_status, arrival = paired_data
        if self.paired_cache_key is not None and k <= self.paired_cache_key:
            return self.paired_cache, self.paired_cache_line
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
                    # Native OpenCV blend + masked copy; avoid Python boolean-index gathers.
                    tint = np.full_like(image, (50, 180, 50))
                    blended = cv2.addWeighted(image, 0.6, tint, 0.4, 0.0)
                    cv2.copyTo(blended, mask, image)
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
        self.paired_cache_key = k
        self.paired_cache = panel
        self.paired_cache_line = f"Pose {len(poses)} | Mask {mask_count} | {pose_status} | {seg_status}"
        self.paired_cache_arrival = arrival
        return panel, self.paired_cache_line

    def draw(self):
        snap = self.snapshot()
        if snap is None:
            canvas = np.zeros((360, 1280, 3), dtype=np.uint8)
            cv2.putText(canvas, "WAITING FOR LIVE D455", (30, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 180, 255), 2)
            cv2.imshow("B53 TensorRT | Live + Paired Pose/Seg", canvas)
            return

        live_k, live_msg, live_view, paired_data, stats, live_age, viewer_fps = snap
        if live_k != self.live_cache_key:
            live = self.to_bgr(live_msg, live_view)
            self.live_cache = cv2.resize(live, (640, 360), interpolation=cv2.INTER_AREA)
            self.live_cache_key = live_k
        live_panel = self.live_cache.copy()
        if live_age > 0.6:
            cv2.putText(live_panel, "CAMERA STALE - HELD FRAME", (10, 55),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
        if CAMERA_ONLY:
            line = f"Camera only | Received {viewer_fps:.1f} FPS | Age {live_age*1000:.0f} ms"
            cv2.rectangle(live_panel, (0, 330), (640, 360), (0, 0, 0), -1)
            cv2.putText(live_panel, line, (8, 350), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255,255,255), 1)
            cv2.imshow("B53 TensorRT | Live + Paired Pose/Seg", live_panel)
            now = time.monotonic()
            if now-self.last_log >= 1.0:
                self.last_log = now
                print(line, flush=True)
            return
        paired_panel, result_line = self.render_paired(paired_data)
        paired_panel = paired_panel.copy()
        if self.paired_cache is not None and time.monotonic()-self.paired_cache_arrival > 0.6:
            cv2.putText(paired_panel, "STALE RESULT - HELD FRAME", (10, 55),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
        canvas = np.hstack((live_panel, paired_panel))
        cv2.rectangle(canvas, (0, 0), (640, 31), (0, 0, 0), -1)
        cv2.rectangle(canvas, (640, 0), (1280, 31), (0, 0, 0), -1)
        cv2.putText(canvas, "LIVE CAMERA", (12, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 1)
        cv2.putText(canvas, "PAIRED POSE + SEG (EXACT FRAME)", (652, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1)
        cv2.rectangle(canvas, (0, 332), (1280, 360), (0, 0, 0), -1)
        line = (
            f"Camera {float(stats.get('camera_input_fps', 0)):.1f} / GUI RX {viewer_fps:.1f} FPS | "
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
            ipc = float(stats.get("intra_process_fps", 0))
            print(result_line + " | " + line + f" | IPC {ipc:.1f} FPS"
                  + f" | Drop {stats.get('overwritten_pending_frames_total', '?')}", flush=True)


def main():
    cv2.setNumThreads(2)
    rclpy.init()
    node = View()
    cv2.namedWindow("B53 TensorRT | Live + Paired Pose/Seg", cv2.WINDOW_NORMAL)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    # Some HighGUI backends return 0 or -1 before mapping the native window,
    # and some never implement WND_PROP_VISIBLE. Neither is an exit signal.
    # Only observe a close after the window has actually reported visible.
    window = "B53 TensorRT | Live + Paired Pose/Seg"
    seen_visible = False
    print("[B53] Viewer started; Q/Esc or Ctrl+C to exit.", flush=True)
    try:
        while rclpy.ok():
            begin = time.monotonic()
            if seen_visible:
                try:
                    visible = cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE)
                except cv2.error:
                    visible = -1
                if visible < 1:
                    print("[B53] Viewer window closed.", flush=True)
                    break
            node.draw()
            if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                print("[B53] Viewer exit key pressed.", flush=True)
                break
            if not seen_visible:
                try:
                    seen_visible = cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) >= 1
                except cv2.error:
                    pass
            time.sleep(max(0.0, 1.0/30.0-(time.monotonic()-begin)))
    except KeyboardInterrupt:
        print("[B53] Viewer interrupted.", flush=True)
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
