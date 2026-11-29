"""Read-only B53 side panel. No additional image subscriptions or GUI threads."""
import os
import time
import threading
from functools import lru_cache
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


def flip_guidance(row, target, zh=True):
    if row.get("flip_target_color") != target or not target:
        return ""
    action = row.get("flip_action")
    if action == "KEEP":
        return "保持原方向 · 0°" if zh else "KEEP 0 deg"
    if action not in ("QUARTER_TURN", "HALF_TURN"):
        return "几何未确认，暂停建议" if zh else "Geometry unconfirmed"
    if row.get("flip_base_valid") != "true":
        return "缺车体TF，仅相机轴" if zh else "No base TF; optical axis only"
    names={"FORWARD":"前","BACK":"后","LEFT":"左","RIGHT":"右",
           "FRONT_LEFT":"左前","FRONT_RIGHT":"右前","REAR_LEFT":"左后","REAR_RIGHT":"右后"}
    motion=row.get("flip_upper_motion","")
    axis=row.get("flip_axis_direction","")
    angle=number(row.get("flip_angle_deg"))
    if motion not in names or axis not in names or angle<0:
        return ""
    if zh:
        return "上表面向%s翻 %.0f° · 轴朝%s（右手）"%(names[motion],angle,names[axis])
    return "Upper face toward %s %.0f deg; RH axis %s"%(motion,angle,axis)

def scene_decision(rows, summary, target):
    tops = [r for r in rows if r.get("top_candidate") == "true"]
    if len(tops) != 1 or summary.get("unresolved_top") != "0":
        return "UNKNOWN / AMBIGUOUS"
    if summary.get("flip_ready") != "true":
        return "WAIT / CONSENSUS " + summary.get("flip_frames","0") + "/5"
    row=tops[0]
    if row.get("flip_target_color")==target and row.get("flip_action"):
        return {"KEEP":"MATCH / NO FLIP","QUARTER_TURN":"FLIP 90 DEG","HALF_TURN":"FLIP 180 DEG"}.get(row["flip_action"],"UNKNOWN")
    return decision(row, target)[0]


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
        if os.getenv("B53_DEBUG_LANG", "zh").lower() != "en" and not chinese_font_path():
            node.get_logger().warn("B53 Chinese panel unavailable: install python3-pil and fonts-noto-cjk, or set B53_DEBUG_FONT. Using English fallback.")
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


def _render_english(stats, rx_fps, draw_fps, preview_age, valid, summary, rows,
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


# Native C++ preview retains its compact ASCII labels and original pixels.
# Only the 5 Hz Python sidebar uses Unicode; no extra image subscriptions.
@lru_cache(maxsize=1)
def chinese_font_path():
    if os.getenv("B53_DEBUG_LANG", "zh").lower() == "en":
        return None
    try:
        from PIL import ImageFont
    except ImportError:
        return None
    paths = (
        os.getenv("B53_DEBUG_FONT", ""),
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJKsc-Regular.otf",
        "/usr/share/fonts/truetype/noto/NotoSansSC-Regular.ttf",
        "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
        "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    )
    for path in paths:
        if not path:
            continue
        try:
            ImageFont.truetype(path, 16)
            return path
        except (OSError, ValueError):
            pass
    return None


@lru_cache(maxsize=12)
def _font(path, size):
    from PIL import ImageFont
    # Noto Sans CJK TTC uses SC at index 2 (JP, KR, SC, TC, HK).
    index = 2 if path.endswith("NotoSansCJK-Regular.ttc") else 0
    try:
        return ImageFont.truetype(path, size, index=index)
    except OSError:
        return ImageFont.truetype(path, size)


ZH_CLASS = {"0": "红色塔基", "1": "蓝色塔基", "2": "双色塔顶"}
ZH_UP = {"RED_UP": "红色朝上", "BLUE_UP": "蓝色朝上", "MIXED": "双色朝上"}
ZH_SOURCE = {"POSE+RGBD": "关键点+RGB-D补检", "RGBD_ONLY": "RGB-D独立补检",
             "POSE+SEG+DEPTH": "双模型 + 深度", "SEG+DEPTH": "分割 + 深度",
             "POSE+SEG": "双模型", "SEG_ONLY": "仅分割", "POSE_ONLY": "仅关键点"}
ZH_REASON = {
    "MIXED_FACE_REQUIRED": "缺少有效双色面",
    "NO_SUPPORTED_COLOR_FACE": "缺少有效颜色面",
    "UP_AXIS_UNCERTAIN": "朝上轴不确定",
    "COLOR_AXIS_CONFLICT": "颜色方向冲突",
    "ASSUMPTIONS_NOT_ENABLED": "水平/双色模型假设未启用",
    "NO_COMPLETE_COLOR_FACE": "缺少完整颜色面",
    "SIZE_CONFLICT": "尺寸冲突",
    "FLIP_UNCERTAIN": "翻转方向不确定",
    "NO_GEOMETRY": "缺少深度几何",
    "NO_SEG": "缺少分割证据",
    "WEIGHT_UNCERTAIN": "融合证据不足",
    "CLASS_CONFLICT": "类别冲突",
    "WEIGHTED": "加权融合",
    "LOCAL_WEIGHTED_STABLE": "方向已稳定",
    "LOCAL_COLOR_GEOMETRY_CANDIDATE": "局部方向候选",
    "LOCAL_TILT_CANDIDATE": "局部倾斜候选",
}


def zh_decision(value):
    if value.startswith("WAIT / CONSENSUS"):
        return "等待多帧确认"
    return {"MATCH / NO FLIP": "方向匹配 · 无需翻转",
            "FLIP 90 DEG": "建议翻转 90°",
            "FLIP 180 DEG": "建议翻转 180°",
            "SET TARGET": "请设置目标方向",
            "UNKNOWN / AMBIGUOUS": "证据不足 / 存在歧义",
            "UNKNOWN": "方向未知"}.get(value, "方向未知")


def _render_chinese(stats, rx_fps, draw_fps, preview_age, valid, summary, rows,
                    target, source, age, tower, path):
    from PIL import Image, ImageDraw
    # Pillow works on RGB. Convert once after drawing the whole sidebar.
    bg, surface, line = "#101923", "#1A2735", "#344658"
    fg, muted, teal = "#EAF1F7", "#A6B7C9", "#66D4DE"
    green, amber, red, blue = "#78DCA3", "#FFD071", "#FF8181", "#6FC8FF"
    image = Image.new("RGB", (WIDTH, HEIGHT), bg)
    draw = ImageDraw.Draw(image)

    def txt(x, y, value, size=14, fill=fg, right=None):
        value = str(value)
        font = _font(path, size)
        limit = (WIDTH-16 if right is None else right)-x
        if draw.textlength(value, font=font) > limit:
            while value and draw.textlength(value+"…", font=font) > limit:
                value = value[:-1]
            value += "…"
        draw.text((x,y), value, font=font, fill=fill, anchor="lt")

    def card(x0,y0,x1,y1,fill=surface):
        draw.rounded_rectangle((x0,y0,x1,y1),radius=8,fill=fill)

    def stat(k):
        v=number(stats.get(k))
        return "%.1f"%v if v>=0 else "--"

    def fps(k):
        v=number(stats.get(k))
        return "%.1f"%v if v>=0 else "--"

    def bar(x,y,w,frac,fill):
        draw.rounded_rectangle((x,y,x+w,y+5),radius=2,fill=line)
        length=int(w*max(0.,min(1.,number(frac,0.))))
        if length>0:
            draw.rectangle((x,y,x+length,y+5),fill=fill)

    txt(14,12,"MEIC · 女娲视觉调试",23)
    txt(16,42,"B53  /  只读诊断 · 不授权执行",13,muted)
    txt(16,65,"01  实时性能",15,teal)
    for i,(label,value) in enumerate((
            ("相机接收",fps("intra_process_fps")),
            ("关键点",fps("pose_completed_fps")),
            ("实例分割",fps("seg_completed_fps")),
            ("深度几何",fps("geometry_fps")))):
        x=14+i*114
        card(x,86,x+108,140)
        txt(x+8,93,label,12,muted,x+105)
        txt(x+8,112,value+" FPS",16,fg,x+105)
    txt(16,149,"渲染 %s  接收 %.1f  显示 %.1f FPS" %
        (stat("render_fps"),rx_fps,draw_fps),13)
    txt(16,169,"预览 %s ms  双模型 %s ms  几何 %s ms" %
        ("%.0f"%preview_age if np.isfinite(preview_age) else "--",
         stat("paired_wall_ms"),stat("depth_preview_ms")),13,muted)
    sync={"EXACT":"精确","APPROX":"近邻","NO_DEPTH":"缺深度","NO_INFO":"缺标定",
          "PAIR_SKEW":"时间冲突","GRID_INVALID":"网格错误","CALIB_INVALID":"标定错误"}.get(
              summary.get("rgbd_sync"),"--") if valid else "--"
    txt(16,189,"同步 %s  D %s / K %s ms  覆盖帧 %s" %
        (sync,summary.get("rgbd_depth_delta_ms","--") if valid else "--",
         summary.get("rgbd_info_delta_ms","--") if valid else "--",
         stats.get("overwritten_pending_frames_total","--")),12,muted)
    txt(16,213,"02  塔顶方向与翻转",15,teal)
    card(14,234,WIDTH-14,359)
    src={"MANUAL":"手动目标","NOT SET":"未设置","TARGET CONFLICT":"目标冲突"}.get(source,source)
    if source.startswith("TOWER "):
        src="塔位参考 "+source.split(" REF ")[0][6:]
    txt(24,243,"目标：%s  |  %s" % (ZH_UP.get(target,"未确定"),src),14)
    txt(24,263,"塔位 %s · 未绑定相机与塔位" % (tower or "--"),12,muted)
    result=scene_decision(rows,summary,target) if valid else "STALE"
    status=zh_decision(result) if valid else "等待新证据 / 已过期"
    tint=green if result.startswith("MATCH") else amber
    txt(24,283,status,22,tint)
    if valid:
        count=number(summary.get("flip_frames"),0)
        txt(24,313,"方向确认 %s/5  |  稳定实例 %s" %
            (summary.get("flip_frames","0"),summary.get("weighted_stable","?")),13)
        bar(24,350,150,count/5,green if summary.get("flip_ready")=="true" else amber)
        guidance=[flip_guidance(r,target) for r in rows if r.get("top_candidate")=="true"]
        guidance=[g for g in guidance if g]
        if len(guidance)==1 and summary.get("unresolved_top")=="0":
            txt(24,332,guidance[0],13,amber)
        else:
            txt(190,332,"证据 %.0f ms · 未决 %s" % (age,summary.get("unresolved_top","?")),12,muted)
    else:
        txt(24,318,"不沿用旧方向，不输出翻转建议",13,muted)
    txt(16,371,"03  物料与整塔候选",15,teal)
    if valid:
        txt(16,392,"塔%s  %s/3 %s %s | 合%s 拆%s 补%s" %
            (summary.get("tower_candidates","0"),summary.get("tower_layers","0"),
             summary.get("tower_sequence",""),
             "推断" if summary.get("tower_inferred")=="true" else "",
             summary.get("physical_merged","0"),summary.get("physical_split","0"),
             summary.get("rgbd_recovered_processed","0")),12,muted)
    ordered=sorted(rows,key=lambda r:(r.get("top_candidate")!="true",r.get("top_rejected")!="true"))
    # Six compact, two-line entries; important candidates first.
    for i,r in enumerate(ordered[:6]):
        y=411+i*39
        cid=r.get("class_id")
        raw=r.get("raw_fused_class",cid)
        name=ZH_CLASS.get(cid,"待确认")
        if cid not in ZH_CLASS and raw in ZH_CLASS:
            name+="("+ZH_CLASS[raw]+")"
        if r.get("inferred")=="true": name+=" [推断]"
        elif r.get("physical_source")=="MERGED_COLOR_HALVES": name+=" [合并]"
        tint={"0":red,"1":blue,"2":amber}.get(cid,muted)
        card(14,y,WIDTH-14,y+36)
        draw.rectangle((14,y+5,17,y+31),fill=tint)
        txt(23,y+3,"#%s  %s  |  %s  |  %s mm" %
            (r.get("track_id",r.get("instance","?")),name,
             ZH_SOURCE.get(r.get("source"),r.get("source","未知")),r.get("outline_mm","--")),13,tint)
        if r.get("top_rejected")=="true":
            key="outline_mm" if r.get("size_reject_reason")=="MULTI_PLANE_OUTLINE_GT_260MM" else "supported_span_mm"
            detail="塔顶尺寸否决：%s mm"%r.get(key,"--")
            detail_color=amber
        elif r.get("top_candidate")=="true":
            detail_color=muted
            if r.get("up","UNKNOWN")!="UNKNOWN":
                code,angle=decision(r,target)
                detail=ZH_UP.get(r["up"],"未知")+" · "+zh_decision(code)
                if angle>=0: detail+=" %.1f°"%angle
                detail_color=green if code.startswith("MATCH") else amber
            elif r.get("local_up"):
                local=dict(r,up=r["local_up"],red_angle_deg=r.get("local_red_angle_deg"),
                           blue_angle_deg=r.get("local_blue_angle_deg"),orientation_reason="LOCAL_WEIGHTED_STABLE")
                code,angle=decision(local,target)
                detail="仅局部："+zh_decision(code)
                if angle>=0: detail+=" %.1f°"%angle
                detail_color=amber
            elif r.get("raw_up","UNKNOWN")!="UNKNOWN":
                detail=ZH_UP.get(r["raw_up"],"未知")+" · 等待确认"
            else:
                detail="%s  红%s 蓝%s" % (
                    ZH_REASON.get(r.get("orientation_reason"),"方向未确认"),
                    r.get("red_fraction","--"),r.get("blue_fraction","--"))
        else:
            short=lambda v: {"0":"红","1":"蓝","2":"顶"}.get(v,"-")
            detail="关键点%s 分割%s | 权重分%s | %s帧 · %s点" % (
                short(r.get("pose_class")),short(r.get("seg_class")),
                r.get("fusion_scores","--"),r.get("class_frames","0"),r.get("corner_pairs","0"))
            detail_color=muted
        if r.get("top_candidate")=="true" and r.get("top_rejected")!="true":
            guide=flip_guidance(r,target)
            if guide: detail=guide
        txt(23,y+20,detail,12,detail_color)
    if not ordered:
        txt(23,423,"暂无有效实例证据",14,muted)
    if len(ordered)>6:
        txt(16,649,"另有 %d 个实例（优先显示塔顶及否决项）"%(len(ordered)-6),12,muted)
    draw.line((14,670,WIDTH-14,670),fill=line)
    txt(16,680,"上：原始 YOLO  下：单块几何  青色括号：整塔候选",12,muted)
    txt(16,699,"I/虚线：尺寸推断 H：短暂保留 绿环：融合点；未验平放",12,muted)
    return np.asarray(image)[:,:,::-1].copy()


def render_panel(stats, rx_fps, draw_fps, preview_age, valid, summary, rows,
                 target, source, age, tower):
    args=(stats,rx_fps,draw_fps,preview_age,valid,summary,rows,target,source,age,tower)
    path=chinese_font_path()
    if path:
        return _render_chinese(*args,path)
    return _render_english(*args)
