"""Read-only B53 side panel. No additional image subscriptions or GUI threads."""
import os
import time
import threading
import cv2
import numpy as np

WINDOW = "MEIC_nvwa_vision_debug"
WIDTH, HEIGHT = 480, 720
BG = (25, 29, 35)
FG = (230, 236, 242)
MUTED = (156, 167, 180)
GREEN = (130, 220, 120)
AMBER = (75, 211, 255)
RED = (85, 90, 255)
CYAN = (255, 225, 65)


def fields(s):
    return {v.key: v.value for v in s.values}


def number(x, fallback=-1.):
    try:
        n = float(x)
        return n if np.isfinite(n) else fallback
    except (TypeError, ValueError):
        return fallback


def decision(row, target):
    if target not in ("RED_UP", "BLUE_UP"):
        return "SET TARGET", -1.
    up = row.get("up", "UNKNOWN")
    angle = number(row.get("red_angle_deg" if target == "RED_UP" else "blue_angle_deg"))
    tol = 15.1 if row.get("orientation_reason") in ("LOCAL_TILT_CANDIDATE","LOCAL_WEIGHTED_STABLE") else 5.1
    if up == target and 0 <= angle <= tol:
        return "MATCH / NO FLIP", angle
    if up == "MIXED" and 90-tol <= angle <= 90+tol:
        return "FLIP 90 DEG", angle
    if up in ("RED_UP", "BLUE_UP") and up != target and 180-tol <= angle <= 180.1:
        return "FLIP 180 DEG", angle
    return "UNKNOWN", angle


def scene_decision(rows, summary, target):
    tops = [r for r in rows if r.get("top_candidate") == "true"]
    if len(tops) != 1 or summary.get("unresolved_top") != "0":
        return "UNKNOWN / AMBIGUOUS"
    if summary.get("flip_ready") != "true":
        return "WAIT / CONSENSUS " + summary.get("flip_frames","0") + "/5"
    return decision(tops[0], target)[0]


def compose(frame, panel):
    """Preserve all source pixels and never change SHM capacity/protocol."""
    h, w = frame.shape[:2]
    out = np.full((max(h, HEIGHT), w + WIDTH, 3), BG, np.uint8)
    out[:h, :w] = frame
    out[:HEIGHT, w:] = panel
    return out


class TaskPanel:
    def __init__(self, node):
        from diagnostic_msgs.msg import DiagnosticArray
        from nvwa_interfaces.msg import TowerState
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.node = node
        self.lock = threading.Lock()
        self.frame = None
        self.rx = 0.
        self.reference = None
        self.target = os.getenv("B53_TARGET_UP", "")
        if self.target not in ("RED_UP", "BLUE_UP"):
            self.target = ""
        try:
            self.tower = int(os.getenv("B53_TARGET_TOWER", "0"))
        except ValueError:
            self.tower = 0
        if not 1 <= self.tower <= 8:
            self.tower = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub = node.create_subscription(DiagnosticArray, "/br/diagnostics/b53_task_preview", self.on_frame, qos)
        self.ref_sub = node.create_subscription(TowerState, "/br/tower/finished_reference", self.on_ref, 10)

    def on_frame(self, msg):
        if msg.status and msg.status[0].name == "b53/frame" and fields(msg.status[0]).get("execution_authorized") == "false":
            with self.lock:
                self.frame, self.rx = msg, time.monotonic()

    def on_ref(self, msg):
        if (self.tower and msg.tower_id == self.tower and msg.site_id == self.tower
                and msg.header.frame_id == "map" and msg.verified and msg.state_version > 0
                and .8 <= msg.confidence <= 1 and msg.top_orientation in ("RED_UP", "BLUE_UP")):
            with self.lock:
                if self.reference is None or msg.state_version > self.reference.state_version:
                    self.reference = msg

    def render(self, stats, rx_fps, draw_fps, preview_age, stale):
        with self.lock:
            msg, rx, ref = self.frame, self.rx, self.reference
        target, source = self.target, "MANUAL" if self.target else "NOT SET"
        if ref is not None:
            if target and target != ref.top_orientation:
                target, source = "", "TARGET CONFLICT"
            else:
                target, source = ref.top_orientation, "TOWER %d REF v%d" % (ref.tower_id, ref.state_version)
        stamp = (msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec) if msg else 0
        age = (self.node.get_clock().now().nanoseconds - stamp) / 1e6 if msg else -1.
        valid = bool(msg and not stale and 0 <= age <= 250 and time.monotonic() - rx <= .25)
        summary = fields(msg.status[0]) if valid else {}
        rows = [dict(fields(s), instance=s.name.rsplit("/",1)[-1]) for s in msg.status[1:]] if valid else []
        return render_panel(stats, rx_fps, draw_fps, preview_age, valid, summary, rows,
                            target, source, age, self.tower)


def render_panel(stats, rx_fps, draw_fps, preview_age, valid, summary, rows,
                 target, source, age, tower):
    out = np.full((HEIGHT, WIDTH, 3), BG, np.uint8)
    def text(x, y, value, color=FG, scale=.46, thickness=1):
        value = str(value)
        while value and cv2.getTextSize(value, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)[0][0] > WIDTH-x-10:
            value = value[:-1]
        cv2.putText(out, value, (x,y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv2.LINE_AA)
    def rule(y):
        cv2.line(out, (14,y), (WIDTH-14,y), (63,70,80), 1)
    def stat(k):
        v = number(stats.get(k))
        return "%.1f" % v if v >= 0 else "--"
    text(15,27,"MEIC / VISION DEBUG",FG,.70,2)
    text(15,47,"B53  |  READ ONLY  |  NO ACTUATION",MUTED,.43)
    rule(57)
    text(15,78,"PERFORMANCE",CYAN,.50,1)
    text(15,98,"IPC %s   Pose %s   Seg %s FPS" % (stat("intra_process_fps"),stat("pose_completed_fps"),stat("seg_completed_fps")))
    text(15,117,"Render %s   Geo %s   GUI %.1f FPS" % (stat("render_fps"),stat("geometry_fps"),draw_fps))
    text(15,136,"RX %.1f   Preview age %s ms" % (rx_fps, "%.0f"%preview_age if np.isfinite(preview_age) else "--"))
    text(15,155,"Pair %s ms   Geo %s ms   Drop %s" % (stat("paired_wall_ms"),stat("depth_preview_ms"),stats.get("overwritten_pending_frames_total","--")))
    rule(166)
    text(15,187,"TASK / TOP ORIENTATION",CYAN,.50)
    text(15,207,"Target: %s   |   %s" % (target or "UNKNOWN",source))
    text(15,226,"Site: %s   |   no camera-to-site binding" % (tower or "--"),MUTED,.43)
    if valid:
        text(15,245,"Evidence seq %s  age %.0f ms (independent)" % (summary.get("sequence","?"),age),MUTED,.43)
        result = scene_decision(rows,summary,target)
        text(15,272,result,GREEN if result.startswith("MATCH") else AMBER,.67,2)
        text(15,293,"Merged P/S %s/%s  Size P/I %s/%s  Unassoc %s" % (
            summary.get("merged_pose","?"),summary.get("merged_seg","?"),
            summary.get("size_rejected_pose","?"),summary.get("size_rejected_seg","?"),
            summary.get("unresolved_top","?")),FG,.43)
        text(15,312,"PS %s S %s P %s | Stable %s | Flip %s/5" % (
            summary.get("paired_instances","?"),summary.get("seg_only","?"),summary.get("pose_only","?"),
            summary.get("weighted_stable","?"),summary.get("flip_frames","0")),MUTED,.43)
    else:
        text(15,272,"WAITING / STALE",AMBER,.67,2)
        text(15,293,"No fresh RGB-D task evidence",MUTED)
    rule(323)
    text(15,344,"INSTANCE EVIDENCE",CYAN,.50)
    # Keep known/uncertain tops and rejected candidates visible even in clutter.
    ordered = sorted(rows,key=lambda r: (r.get("top_candidate")!="true",r.get("top_rejected")!="true"))
    for i,r in enumerate(ordered[:8]):
        y=366+i*36
        cid=r.get("class_id")
        name={"0":"RED BASE","1":"BLUE BASE","2":"TOP"}.get(cid,"UNKNOWN")
        color={"0":RED,"1":CYAN,"2":AMBER}.get(cid,MUTED)
        text(15,y,"#%s %s | %s | %s mm" % (
            r.get("track_id",r.get("instance","?")),name,r.get("source","?"),r.get("outline_mm","?")),color,.43)
        if r.get("top_rejected")=="true":
            key="outline_mm" if r.get("size_reject_reason")=="MULTI_PLANE_OUTLINE_GT_260MM" else "supported_span_mm"
            text(28,y+15,"TOP REJECTED: size %s mm"%r.get(key,"?"),AMBER,.40)
        elif r.get("top_candidate")=="true":
            result,angle=decision(r,target)
            if r.get("up","UNKNOWN")=="UNKNOWN" and r.get("local_up"):
                local=dict(r,up=r["local_up"],red_angle_deg=r.get("local_red_angle_deg"),
                           blue_angle_deg=r.get("local_blue_angle_deg"),orientation_reason="LOCAL_WEIGHTED_STABLE")
                result,angle=decision(local,target)
                text(28,y+15,"LOCAL ONLY: %s %s"%(result,"%.1f deg"%angle if angle>=0 else ""),AMBER,.38)
            elif r.get("up","UNKNOWN")=="UNKNOWN":
                raw=r.get("raw_up","UNKNOWN")
                text(28,y+15,"%s R%s B%s | C%s" % (
                    raw+" pending" if raw!="UNKNOWN" else r.get("orientation_reason","?"),
                    r.get("red_fraction","?"),r.get("blue_fraction","?"),r.get("class_frames","0")),MUTED,.36)
            else:
                text(28,y+15,"%s | %s%s%s"%(r.get("up"),result," %.1f deg"%angle if angle>=0 else "",
                    " ~level" if r.get("orientation_reason")=="LOCAL_TILT_CANDIDATE" else ""),GREEN if result.startswith("MATCH") else AMBER,.40)
        else:
            short=lambda v: {"0":"R","1":"B","2":"T"}.get(v,"-")
            text(28,y+15,"P%s S%s | W%s | C%s K%s %spx" % (
                short(r.get("pose_class")),short(r.get("seg_class")),r.get("fusion_scores","--"),
                r.get("class_frames","0"),r.get("corner_pairs","0"),r.get("corner_error_px","--")),MUTED,.38)
    if len(ordered)>8:
        text(15,661,"+%d more instances"%(len(ordered)-8),MUTED,.40)
    rule(673)
    text(15,692,"Green ring: agreed Pose + mask-depth corner",MUTED,.43)
    text(15,710,"Orientation only; no tower structure or motion approval.",MUTED,.40)
    return out
