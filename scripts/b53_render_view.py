"""Lightweight display of C++ composed same-frame preview. No raw image or mask subscriptions."""
import time
import os
from b53_debug_panel import WINDOW, TaskPanel, compose
import threading
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from diagnostic_msgs.msg import DiagnosticArray

from rclpy.executors import ExternalShutdownException


class Viewer(Node):
    def __init__(self):
        super().__init__("b53_render_view")
        self.lock = threading.Lock()
        self.image = None
        self.arrival = 0.0
        self.count = 0
        self.stats = {}
        self.stats_arrival = 0.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, "/br/vision/debug/rendered", self.on_image, qos)
        self.create_subscription(DiagnosticArray, "/br/diagnostics/box_pipeline_stats", self.on_stats, qos)

    def on_image(self, msg):
        if (msg.encoding != "bgr8" or not msg.width or not msg.height
                or msg.step < msg.width * 3 or len(msg.data) < msg.step * msg.height):
            return
        with self.lock:
            self.image = msg
            self.arrival = time.monotonic()
            self.count += 1

    def on_stats(self, msg):
        if msg.status:
            with self.lock:
                self.stats = {v.key: v.value for v in msg.status[0].values}
                self.stats_arrival = time.monotonic()


def main():
    cv2.setNumThreads(1)
    rclpy.init()
    node = Viewer()
    task_panel = TaskPanel(node)
    console_stats = os.getenv("B53_CONSOLE_STATS", "0") == "1"
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    def spin_until_shutdown():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
    spin = threading.Thread(target=spin_until_shutdown, daemon=True)
    spin.start()
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, 1120, 720)
    visible = False
    last = time.monotonic()
    last_count = 0
    rx = 0.0
    cached = None
    cached_msg = None
    sidebar = task_panel.render({}, 0., 0., float("inf"), True)
    next_panel = 0.
    last_stale = None
    drawn = 0
    draw_fps = 0.
    print("[B53] C++ preview viewer ready; Q/Esc or Ctrl+C to exit.", flush=True)
    try:
        while rclpy.ok():
            begin = time.monotonic()
            with node.lock:
                msg, arrival, count = node.image, node.arrival, node.count
                stats = dict(node.stats) if begin-node.stats_arrival<=3. else {}
            if begin - last >= 1.0:
                rx = (count - last_count) / (begin - last)
                draw_fps = drawn/(begin-last)
                drawn = 0
                last, last_count = begin, count
                if console_stats: print("IPC={} Pose={} Seg={} Render={} GUI_RX={:.1f} FPS | Drop={} RenderDrop={} RenderErr={}".format(
                    stats.get("intra_process_fps", "?"), stats.get("pose_completed_fps", "?"),
                    stats.get("seg_completed_fps", "?"), stats.get("render_fps", "?"), rx,
                    stats.get("overwritten_pending_frames_total", "?"),
                    stats.get("render_dropped_total", "?"), stats.get("render_errors_total", "?")), flush=True)
            new_frame = msg is not None and msg is not cached_msg
            if new_frame:
                cached = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width*3].reshape(msg.height, msg.width, 3).copy()
                cached_msg = msg
            panel = cached.copy() if cached is not None else np.zeros((360, 640, 3), np.uint8)
            stale = msg is None or begin - arrival > .5
            line = "WAITING / STALE - held preview" if stale else "C++ overlay | GUI RX %.1f FPS" % rx
            cv2.rectangle(panel, (0, panel.shape[0]-22), (panel.shape[1]-1, panel.shape[0]-1), (20,20,20), -1)
            cv2.putText(panel, line, (5, panel.shape[0]-7), cv2.FONT_HERSHEY_SIMPLEX, .48,
                        (0,100,255) if stale else (255,255,255), 1)
            if visible:
                try:
                    if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                        break
                except cv2.error:
                    break
            if begin >= next_panel or stale != last_stale:
                next_panel = begin+.2
                sidebar = task_panel.render(stats,rx,draw_fps,(begin-arrival)*1000 if msg else float("inf"),stale)
            cv2.imshow(WINDOW, compose(panel,sidebar))
            if new_frame:
                drawn += 1
            last_stale = stale
            if cv2.waitKey(1) & 255 in (27, ord("q")):
                break
            try:
                visible = visible or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) >= 1
            except cv2.error:
                pass
            time.sleep(max(0., 1./30. - (time.monotonic()-begin)))
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        spin.join(timeout=2)
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
