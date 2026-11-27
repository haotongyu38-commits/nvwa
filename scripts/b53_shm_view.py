"""Read the latest native BGR8 preview via a private /dev/shm mailbox."""
import errno
import fcntl
import mmap
import os
import struct
import sys
import time
import threading
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray

HEADER = struct.Struct("<QQIIII")
CAPACITY = 640 * 720 * 3
SIZE = HEADER.size + CAPACITY
from b53_debug_panel import WINDOW, TaskPanel, compose


class Mailbox:
    def __init__(self, path):
        self.path = path
        self.fd = None
        self.mm = None
        self.sequence = 0

    def read(self):
        if self.mm is None:
            try:
                fd = os.open(self.path, os.O_RDONLY | os.O_CLOEXEC | os.O_NOFOLLOW)
            except FileNotFoundError:
                return None
            try:
                if os.fstat(fd).st_size != SIZE:
                    os.close(fd)
                    return None
                self.mm = mmap.mmap(fd, SIZE, access=mmap.ACCESS_READ)
                self.fd = fd
            except Exception:
                os.close(fd)
                raise
        try:
            fcntl.flock(self.fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except OSError as e:
            if e.errno in (errno.EAGAIN, errno.EACCES, errno.EINTR):
                return None
            raise
        try:
            seq, stamp, w, h, stride, size = HEADER.unpack_from(self.mm)
            if not seq or seq == self.sequence:
                return None
            if not (0 < w <= 640 and 0 < h <= 720 and stride == w * 3
                    and size == stride * h and size <= CAPACITY):
                raise RuntimeError("Invalid preview header")
            pixels = self.mm[HEADER.size:HEADER.size + size]
            skipped = max(0, seq - self.sequence - 1) if self.sequence else 0
            self.sequence = seq
            return np.frombuffer(pixels, np.uint8).reshape(h, w, 3), stamp, skipped
        finally:
            fcntl.flock(self.fd, fcntl.LOCK_UN)

    def close(self):
        if self.mm is not None:
            self.mm.close()
        if self.fd is not None:
            os.close(self.fd)


class Stats(Node):
    def __init__(self):
        super().__init__("b53_shm_view")
        self.lock = threading.Lock()
        self.values = {}
        self.received_at = 0.
        self.create_subscription(DiagnosticArray, "/br/diagnostics/box_pipeline_stats",
                                 self.receive, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    def receive(self, msg):
        if msg.status:
            with self.lock:
                self.values = {v.key: v.value for v in msg.status[0].values}
                self.received_at = time.monotonic()


class LatestReader:
    """Independent mailbox reader; HighGUI never holds its lock or the SHM lock."""
    def __init__(self, path):
        self.mailbox = Mailbox(path)
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.latest = None
        self.received = self.source_skipped = self.gui_skipped = 0
        self.error = None
        self.thread = threading.Thread(target=self.run, name="b53-shm-reader")

    def start(self):
        self.thread.start()

    def run(self):
        try:
            while not self.stop.is_set():
                begin = time.monotonic()
                frame = self.mailbox.read()
                if frame is not None:
                    pixels, stamp, lost = frame
                    with self.lock:
                        self.received += 1
                        self.source_skipped += lost
                        if self.latest is not None:
                            self.gui_skipped += 1
                        self.latest = (pixels, stamp)
                self.stop.wait(max(0., 1./120. - (time.monotonic()-begin)))
        except Exception as exc:
            with self.lock:
                self.error = exc
        finally:
            self.mailbox.close()

    def take(self):
        with self.lock:
            if self.error is not None:
                raise RuntimeError("SHM reader failed") from self.error
            frame, self.latest = self.latest, None
            return frame, self.received, self.source_skipped, self.gui_skipped

    def close(self):
        self.stop.set()
        self.thread.join()


def main():
    if len(sys.argv) != 2:
        raise SystemExit("Usage: b53_shm_view.py /dev/shm/.../frame")
    cv2.setNumThreads(1)
    path = sys.argv[1]
    rclpy.init(args=[])
    stats = Stats()
    task_panel = TaskPanel(stats)
    console_stats = os.getenv("B53_CONSOLE_STATS", "0") == "1"
    executor = SingleThreadedExecutor()
    executor.add_node(stats)
    def spin_until_shutdown():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
    spin = threading.Thread(target=spin_until_shutdown, daemon=True)
    spin.start()
    reader = LatestReader(path)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, 1120, 720)
    cached = np.zeros((360, 640, 3), np.uint8)
    stamp = 0
    seen_visible = False
    sidebar = task_panel.render({}, 0., 0., float("inf"), True)
    next_panel = 0.
    was_stale = None
    rx_fps = draw_fps = 0.
    drawn = last_received = 0
    last = time.monotonic()
    next_window_check = last
    draw_costs = []
    event_costs = []
    print("[B53] Shared-memory display ready. Q/Esc or Ctrl+C to exit.", flush=True)
    reader.start()
    try:
        while rclpy.ok():
            begin = time.monotonic()
            frame, received, source_skipped, gui_skipped = reader.take()
            if frame is not None:
                cached, stamp = frame
                # The right panel is composed locally, outside SHM.
            age_ms = (time.monotonic_ns() - stamp) / 1e6 if stamp else float("inf")
            stale = age_ms > 500
            report = begin - last >= 1.
            if report:
                elapsed = begin - last
                rx_fps = (received - last_received) / elapsed
                draw_fps = drawn / elapsed
                with stats.lock:
                    s = dict(stats.values) if begin - stats.received_at <= 3. else {}
                draw_p95 = float(np.percentile(draw_costs, 95)) if draw_costs else 0.
                event_p95 = float(np.percentile(event_costs, 95)) if event_costs else 0.
                if console_stats: print("IPC={} Pose={} Seg={} Render={} GUI_RX={:.1f} GUI_DRAW={:.1f} FPS | PreviewAge={:.1f}ms | DrawP95={:.1f}ms EventP95={:.1f}ms | Drop={} RenderDrop={} SHMBusy={} SHM_skip={} GUI_skip={} MaskRLE_skip={} RenderErr={} | Pre={}ms PoseWall={}ms SegWall={}ms SegDecode={}ms Pair={}ms Geo={}ms GeoDone={} GeoSkip={} GeoExp={} GeoErr={}".format(
                    s.get("intra_process_fps", "?"), s.get("pose_completed_fps", "?"),
                    s.get("seg_completed_fps", "?"), s.get("render_fps", "?"), rx_fps, draw_fps, age_ms,
                    draw_p95, event_p95, s.get("overwritten_pending_frames_total", "?"),
                    s.get("render_dropped_total", "?"), s.get("preview_busy_total", "?"),
                    source_skipped, gui_skipped, s.get("seg_no_subscriber_total", "?"),
                    s.get("render_errors_total", "?"),
                    *[("%.1f" % float(s[k])) if k in s else "?" for k in (
                        "preprocess_ms", "pose_wall_ms", "seg_wall_ms", "seg_decode_ms",
                        "paired_wall_ms", "depth_preview_ms")],
                    s.get("geometry_completed_total","?"), s.get("geometry_skipped_total","?"),
                    s.get("geometry_expired_total","?"), s.get("geometry_errors_total","?")), flush=True)
                last, last_received, drawn = begin, received, 0
                draw_costs.clear()
                event_costs.clear()
            panel_due = begin >= next_panel or stale != was_stale
            if panel_due:
                next_panel = begin + .2
                with stats.lock:
                    current_stats = dict(stats.values) if begin - stats.received_at <= 3. else {}
                sidebar = task_panel.render(current_stats, rx_fps, draw_fps, age_ms, stale)
            if frame is not None or stale != was_stale or report or panel_due:
                draw_begin = time.monotonic()
                panel = cached.copy()
                h, w = panel.shape[:2]
                cv2.rectangle(panel, (0, h-22), (w-1, h-1), (20,20,20), -1)
                line = ("WAITING FOR FIRST FRAME" if not stamp else
                        "DISPLAY STALE - held preview" if stale else
                        "SHM | RX %.1f DRAW %.1f FPS | age %.0f ms" % (rx_fps, draw_fps, age_ms))
                cv2.putText(panel, line, (5, h-7), cv2.FONT_HERSHEY_SIMPLEX, .43,
                            (0,100,255) if stale else (255,255,255), 1)
                cv2.imshow(WINDOW, compose(panel, sidebar))
                draw_costs.append((time.monotonic()-draw_begin)*1000.)
                if frame is not None:
                    drawn += 1
                was_stale = stale
            event_begin = time.monotonic()
            key = cv2.waitKey(1) & 255
            event_costs.append((time.monotonic()-event_begin)*1000.)
            if key in (27, ord("q")):
                break
            # Checking the window manager on every polling iteration is unnecessary.
            if begin >= next_window_check:
                next_window_check = begin + .25
                try:
                    v = cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE)
                    if seen_visible and v < 1:
                        break
                    seen_visible = seen_visible or v >= 1
                except cv2.error:
                    if seen_visible:
                        break
            time.sleep(max(0., 1./60. - (time.monotonic()-begin)))
    except KeyboardInterrupt:
        pass
    finally:
        reader.close()
        executor.shutdown()
        spin.join(timeout=2)
        cv2.destroyAllWindows()
        stats.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
