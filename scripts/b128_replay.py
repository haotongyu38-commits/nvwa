#!/usr/bin/env python3
"""Lossless, fixed-input, step/ack BR RGB-D replay. ROS Humble, optical-local only."""
import argparse
import collections
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import sqlite3
import statistics
import subprocess
import sys
import time
import zlib

ROOT = Path(__file__).resolve().parents[1]
BASE = Path(os.environ.get("B128_REPLAY_ROOT", str(Path.home() / "nvwa_replay"))).expanduser().resolve()
TOPICS = ("/br/wrist/color/image_raw",
          "/br/wrist/aligned_depth_to_color/image_raw",
          "/br/wrist/color/camera_info")
TRACE = "/br/diagnostics/b54_trace"
REPLAY_ACK = "/br/diagnostics/b128_replay_ack"
VIDEO_TOPIC = "/br/vision/debug/replay_geometry"
SCHEMA = "b128_rgbd_cdr_v1"
FLAGS = {"B121_TRACKING": "1", "B123_SHADOW": "1", "B123_EDGE_SHADOW": "1",
         "B123_FAR_MASK": "1", "B128_ZOOM": "off", "B128_METRIC_RECT": "preview",
         "B54_JITTER_AUDIT": "1", "B53_SHOW_DEBUG": "0", "B54_TRACK_USE_ODOM": "0",
         "B56_ENABLE_IMU": "0", "B54_LIVE": "1"}
BINS = ("<1", "1-1.5", "1.5-2", "2-2.5", "2.5-3", "3-4", "other", "unknown")

def die(message):
    raise RuntimeError(message)

def token(s):
    if not s or not all(c.isascii() and (c.isalnum() or c in "_-.") for c in s) or s in (".", ".."):
        raise argparse.ArgumentTypeError("use a simple dataset/run name")
    return s

def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for buf in iter(lambda: f.read(1024 * 1024), b""):
            h.update(buf)
    return h.hexdigest()

def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, sort_keys=True) + "\n")

def read_json(path):
    return json.loads(path.read_text())

def cmd(*args):
    return subprocess.check_output(args, cwd=ROOT, text=True).strip()

def stamp(m):
    return int(m.header.stamp.sec) * 10**9 + m.header.stamp.nanosec

def valid_triplet(rgb, depth, info, tolerance):
    ts = [stamp(m) for m in (rgb, depth, info)]
    if min(ts) <= 0 or max(ts)-min(ts) > tolerance:
        return False
    if not rgb.header.frame_id or any(m.header.frame_id != rgb.header.frame_id for m in (depth, info)):
        return False
    if rgb.encoding not in ("rgb8", "bgr8") or depth.encoding not in ("16UC1", "32FC1") or depth.is_bigendian:
        return False
    if not (0 < rgb.width <= 4096 and 0 < rgb.height <= 4096):
        return False
    if any((m.width, m.height) != (rgb.width, rgb.height) for m in (depth, info)):
        return False
    for m, bytes_per in ((rgb, 3), (depth, 2 if depth.encoding == "16UC1" else 4)):
        if m.step < m.width*bytes_per or len(m.data) < m.step*m.height:
            return False
    return len(info.k) == 9 and all(math.isfinite(v) for v in info.k) and info.k[0] > 0 and info.k[4] > 0

def interval(fps):
    # Pipeline admits geometry only after at least 30ms acquisition separation.
    return max(30_000_000, round(1e9/fps)) if fps < 30 else 30_000_000

def launch(args, log, env):
    fd = open(log, "w")
    try:
        return subprocess.Popen(args, cwd=ROOT, env=env, stdout=fd, stderr=subprocess.STDOUT,
                                start_new_session=True)
    finally:
        fd.close()

def stop(proc):
    if proc is None:
        return
    # Stop only our process group, not a ROS daemon or another user's node.
    if proc.poll() is None:
        for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
            try:
                os.killpg(proc.pid, sig)
                proc.wait(timeout=timeout)
                break
            except ProcessLookupError:
                break
            except subprocess.TimeoutExpired:
                continue

def child_ok(proc, log):
    if proc.poll() is not None:
        die(f"Child exited {proc.returncode}; see {log}")

def ros_setup():
    # A separate localhost-only DDS domain, deliberately not the live BR domain.
    domain = int(os.environ.get("B128_REPLAY_DOMAIN", "88"))
    if not 1 <= domain <= 232 or domain == 21:
        die("Use an unused dedicated replay domain, not the live domain 21")
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import Image, CameraInfo
    from diagnostic_msgs.msg import DiagnosticArray
    from rosgraph_msgs.msg import Clock
    from rclpy.serialization import serialize_message, deserialize_message
    from rclpy.signals import SignalHandlerOptions
    # Keep Python KeyboardInterrupt semantics for recording finalization.
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("b128_replay_controller")
    qos = QoSProfile(depth=16, reliability=ReliabilityPolicy.BEST_EFFORT)
    reliable = QoSProfile(depth=8, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)
    return rclpy, node, qos, reliable, (Image, Image, CameraInfo), DiagnosticArray, Clock, serialize_message, deserialize_message

def spin_for(rclpy, node, duration):
    deadline = time.monotonic()+duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=min(.02, max(0., deadline-time.monotonic())))

def ensure_empty(rclpy, node):
    spin_for(rclpy, node, 1.2)
    other = [(name, ns) for name, ns in node.get_node_names_and_namespaces()
             if (name, ns) != (node.get_name(), node.get_namespace())]
    if other:
        die(f"Replay domain already occupied: {other}. Choose B128_REPLAY_DOMAIN.")

def dataset_dir(name):
    return BASE / "datasets" / name

def config(path):
    from b54_bringup_config import read
    return read(str(path))

class RecordingPreview:
    """Display only: never modify the ROS messages written to the dataset."""
    title = "NVWA RGB-D Recorder"
    def __init__(self, dataset, fps):
        import cv2
        import numpy as np
        self.cv2, self.np = cv2, np
        self.dataset, self.fps = dataset, fps
        self.latest = None
        self.last_arrival = None
        self.first_arrival = None
        self.drawn_count = -1
        self.last_draw = 0.
        cv2.namedWindow(self.title, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.title, 1280, 480)

    def update(self, rgb, depth, info):
        # Keep references only to the most recently SAVED synchronized pair.
        self.latest = (rgb, depth, info)
        self.last_arrival = time.monotonic()
        if self.first_arrival is None:
            self.first_arrival = self.last_arrival

    def poll(self, count, counters):
        cv2, np = self.cv2, self.np
        now = time.monotonic()
        if count != self.drawn_count or now-self.last_draw >= .25:
            canvas = np.zeros((480,1280,3), dtype=np.uint8)
            if self.latest is not None:
                rgb, depth, info = self.latest
                # Respect ROS row padding; input messages remain untouched.
                color = np.frombuffer(rgb.data, dtype=np.uint8).reshape(-1)[:rgb.step*rgb.height]
                color = color.reshape(rgb.height,rgb.step)[:,:rgb.width*3].reshape(rgb.height,rgb.width,3)
                if rgb.encoding == "rgb8":
                    color = cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
                dtype = np.dtype("<u2" if depth.encoding == "16UC1" else "<f4")
                z = np.ndarray((depth.height,depth.width), dtype=dtype,
                               buffer=depth.data,strides=(depth.step,dtype.itemsize))
                meters = z.astype(np.float32)
                if depth.encoding == "16UC1":
                    meters *= .001
                valid = np.isfinite(meters) & (meters > 0.)
                # Fixed scale, so the depth colours remain comparable as
                # the camera moves. Black is invalid, not zero metres.
                scaled = np.zeros(meters.shape,dtype=np.uint8)
                scaled[valid] = (255*np.clip(meters[valid]/4.,0.,1.)).astype(np.uint8)
                coloured = cv2.applyColorMap(scaled,cv2.COLORMAP_TURBO)
                coloured[~valid] = 0
                canvas[48:408,:640] = cv2.resize(color,(640,360),interpolation=cv2.INTER_AREA)
                canvas[48:408,640:] = cv2.resize(coloured,(640,360),interpolation=cv2.INTER_NEAREST)
                cx,cy = depth.width//2,depth.height//2
                patch = meters[max(0,cy-5):cy+6,max(0,cx-5):cx+6]
                samples = patch[np.isfinite(patch)&(patch>0)]
                distance = f"{float(np.median(samples)):.2f} m" if samples.size else "N/A"
                for x in (320,960):
                    cv2.drawMarker(canvas,(x,228),(255,255,255),cv2.MARKER_CROSS,16,1)
                elapsed = max(0., self.last_arrival-self.first_arrival)
                status = "REC" if now-self.last_arrival < 1. else "WAITING FOR NEW PAIR"
                cv2.putText(canvas,f"RGB {rgb.width}x{rgb.height}",(12,70),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1,cv2.LINE_AA)
                cv2.putText(canvas,"Aligned depth 0-4 m",(652,70),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1,cv2.LINE_AA)
                cv2.putText(canvas,f"Center depth: {distance}  |  RGB-D skew: {(stamp(depth)-stamp(rgb))/1e6:+.2f} ms",
                            (12,435),cv2.FONT_HERSHEY_SIMPLEX,.6,(230,230,230),1,cv2.LINE_AA)
            else:
                elapsed=0.
                status="WAITING FOR SYNCHRONIZED RGB-D"
                cv2.putText(canvas,"Waiting for camera / matched RGB-D frames ...",(30,225),cv2.FONT_HERSHEY_SIMPLEX,.8,(230,230,230),2,cv2.LINE_AA)
            active=status=="REC"
            cv2.circle(canvas,(20,23),7,(0,0,255) if active else (0,180,255),-1)
            cv2.putText(canvas,f"{status} | {self.dataset[:38]} | {count} frames | {elapsed:.1f}s | target {self.fps} FPS",
                        (37,30),cv2.FONT_HERSHEY_SIMPLEX,.65,(240,240,240),1,cv2.LINE_AA)
            cv2.putText(canvas,f"Q / ESC / close window: stop and save   |   unpaired: {counters['unpaired_or_invalid']}   |   RGB queue evicted: {counters['queue_evicted_0']}",
                        (12,465),cv2.FONT_HERSHEY_SIMPLEX,.55,(220,220,220),1,cv2.LINE_AA)
            cv2.imshow(self.title,canvas)
            self.drawn_count=count
            self.last_draw=now
        key=cv2.waitKey(1)&0xff
        if key in (ord("q"),ord("Q"),27):
            return False
        try:
            return cv2.getWindowProperty(self.title,cv2.WND_PROP_VISIBLE)>=1
        except cv2.error:
            return False

    def close(self):
        try:
            self.cv2.destroyWindow(self.title)
        except self.cv2.error:
            pass


def record(a):
    if a.fps < 1 or a.fps > 30 or a.seconds < 0 or not math.isfinite(a.seconds):
        die("fps 1..30, seconds >=0 required")
    dest = dataset_dir(a.dataset)
    tmp = dest.with_name(dest.name+".partial")
    if dest.exists() or tmp.exists():
        die(f"Dataset already exists or incomplete: {dest} / {tmp}")
    cfgpath = Path(a.config).resolve()
    cfg = config(cfgpath)
    if int(cfg["ROS_DOMAIN_ID"]) == int(os.environ.get("B128_REPLAY_DOMAIN", "88")):
        die("Replay domain must differ from configured live domain")
    # Fail before creating a partial dataset if the desktop is unavailable.
    # --headless remains an explicit alternative for SSH recordings.
    preview=None
    if not a.headless:
        if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            die("No desktop display; run locally or pass --headless")
        try:
            import cv2
            import numpy
        except ImportError as e:
            die(f"System Python OpenCV/NumPy required for preview: {e}; use --headless if needed")
    tmp.mkdir(parents=True)
    (tmp/"camera.yaml").write_bytes(cfgpath.read_bytes())
    db = sqlite3.connect(tmp/"frames.sqlite3")
    db.execute("CREATE TABLE frames(id INTEGER PRIMARY KEY, stamp INTEGER UNIQUE, depth_stamp INTEGER, info_stamp INTEGER, frame TEXT, rgb BLOB, depth BLOB, info BLOB)")
    db.commit()
    ros = ros_setup()
    rclpy,node,qos,_,types,_,_,serialize,_ = ros
    proc = None
    count = 0
    last = 0
    counters = collections.Counter()
    pending = [collections.deque(maxlen=20) for _ in TOPICS]
    tolerance = round(float(cfg["B53_SYNC_MS"])*1e6)
    clean = False
    def on_msg(i, msg):
        counters[f"received_{i}"] += 1
        if len(pending[i]) == pending[i].maxlen:
            counters[f"queue_evicted_{i}"] += 1
        pending[i].append(msg)

    def drain():
        nonlocal count, last
        while pending[0] and pending[1] and pending[2]:
            rgb = pending[0][0]
            t = stamp(rgb)
            if t <= last or (last and t-last < interval(a.fps)):
                pending[0].popleft()
                counters["cadence_skipped"] += 1
                continue
            d = min(pending[1], key=lambda m: abs(stamp(m)-t))
            k = min(pending[2], key=lambda m: abs(stamp(m)-t))
            if valid_triplet(rgb,d,k,tolerance):
                pending[0].popleft()
                # Consume this acquisition once; keep later arrivals.
                for q, m in ((pending[1],d),(pending[2],k)):
                    while q:
                        v=q.popleft()
                        if v is m:
                            break
                blobs = [zlib.compress(serialize(m),1) for m in (rgb,d,k)]
                db.execute("INSERT INTO frames VALUES(?,?,?,?,?,?,?,?)",
                           (count,t,stamp(d),stamp(k),rgb.header.frame_id,*blobs))
                count += 1
                last=t
                if preview is not None:
                    preview.update(rgb,d,k)
                if count%10==0:
                    db.commit()
                if count%100==0:
                    print(f"recorded {count} paired frames",flush=True)
                continue
            # Wait for the matching exposure unless both streams have already
            # advanced beyond this acquisition. Never synthesize calibration.
            if max(stamp(m) for m in pending[1])>t+tolerance and max(stamp(m) for m in pending[2])>t+tolerance:
                pending[0].popleft()
                counters["unpaired_or_invalid"] += 1
                continue
            break
    try:
        if not a.headless:
            preview=RecordingPreview(a.dataset,a.fps)
            preview.poll(count,counters)
        ensure_empty(rclpy,node)
        subs = [node.create_subscription(typ, topic, lambda m,i=i:on_msg(i,m),qos)
                for i,(typ,topic) in enumerate(zip(types,TOPICS))]
        proc=launch(["ros2","launch","realsense2_camera","rs_launch.py",
                     "camera_namespace:=br","camera_name:=wrist","enable_color:=true",
                     "enable_depth:=true","enable_infra:=false","enable_sync:=true",
                     "align_depth.enable:=true",
                     "rgb_camera.color_profile:="+cfg["B53_COLOR_PROFILE"],
                     "depth_module.depth_profile:="+cfg["B53_DEPTH_PROFILE"]],
                    tmp/"camera.log",os.environ.copy())
        print(f"Recording into {tmp}; move camera through near/far/occlusion/background. Q/Esc in preview or Ctrl+C stops.",flush=True)
        start=time.monotonic()
        first_wall=None
        while True:
            child_ok(proc,tmp/"camera.log")
            rclpy.spin_once(node,timeout_sec=.05)
            drain()
            if preview is not None and not preview.poll(count,counters):
                clean=True
                break
            if count and first_wall is None:
                first_wall=time.monotonic()
            if not count and time.monotonic()-start>40:
                die("No valid RGB-D/CameraInfo triplet in 40s; check camera.log and topic pairing")
            if a.seconds and first_wall is not None and time.monotonic()-first_wall>=a.seconds:
                clean=True
                break
    except KeyboardInterrupt:
        clean=True
    finally:
        if preview is not None:
            preview.close()
        stop(proc)
        db.commit()
        db.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    if not clean or not count:
        die(f"No complete recording. Partial data kept at {tmp}")
    manifest={"schema":SCHEMA,"complete":True,"frames":count,"dataset":a.dataset,
              "requested_fps":a.fps,"minimum_interval_ns":interval(a.fps),
              "sync_tolerance_ns":tolerance,"topics":TOPICS,"record_stats":dict(counters),
              "pending_rgb_on_stop":len(pending[0]),"config_sha256":sha(tmp/"camera.yaml"),
              "frames_sha256":sha(tmp/"frames.sqlite3"),"scope":"optical RGB-D; no IMU/TF/ground truth"}
    write_json(tmp/"manifest.json",manifest)
    tmp.rename(dest)
    print(f"Saved {count} paired frames: {dest}\n{json.dumps(manifest['record_stats'])}",flush=True)

def verify_build():
    if subprocess.run(["git","diff","--quiet","HEAD","--"],cwd=ROOT).returncode:
        die("Tracked source changes exist; commit and build first")
    commit=cmd("git","rev-parse","HEAD")
    receipt=ROOT/"build/nvwa_br_tensorrt/b123_build_receipt"
    receipt_lines=receipt.read_text().splitlines() if receipt.is_file() else []
    if not receipt_lines or receipt_lines[0]!=commit:
        die("Build receipt mismatch: bash scripts/b128_replay.sh build")
    lines=receipt_lines[1:]
    if len(lines)!=3:
        die("Invalid build receipt")
    for line in lines:
        digest,path=line.split(maxsplit=1)
        if sha(Path(path))!=digest:
            die(f"Stale binary: {path}")
    prefix=Path(cmd("ros2","pkg","prefix","nvwa_br_tensorrt")).resolve()
    if prefix not in ((ROOT/"install").resolve(),(ROOT/"install/nvwa_br_tensorrt").resolve()):
        die("Wrong NVWA install prefix")
    exe=prefix/"lib/nvwa_br_tensorrt/br_tensorrt_box_pipeline"
    if not exe.is_file() or not os.access(exe,os.X_OK):
        die(f"Missing pipeline {exe}")
    return commit,exe

def number(v):
    try:
        n=float(v)
        return n if math.isfinite(n) else None
    except (ValueError,TypeError):
        return None

def distance_bin(v):
    d=number(v)
    if d is None:return "unknown"
    for lo,hi,name in ((0,1,"<1"),(1,1.5,"1-1.5"),(1.5,2,"1.5-2"),
                       (2,2.5,"2-2.5"),(2.5,3,"2.5-3"),(3,4.000001,"3-4")):
        if lo<=d<hi:return name
    return "other"

def diagnostic_level(value):
    # ROS 2 DiagnosticStatus.level is declared as byte, not uint8.
    # Humble's generated Python message represents it as a one-byte bytes.
    # Preserve the numeric severity in JSON; also accept integer bindings.
    if isinstance(value, (bytes, bytearray)):
        if len(value) != 1:
            raise ValueError("DiagnosticStatus.level must contain exactly one byte")
        return value[0]
    if not isinstance(value, int) or not 0 <= value <= 255:
        raise ValueError("Invalid DiagnosticStatus.level")
    return value

def pack_trace(msg):
    return [{"name":s.name,"message":s.message,"level":diagnostic_level(s.level),
             "values":{v.key:v.value for v in s.values}} for s in msg.status]

def rows_for(result):
    return result["status"]

def summarize(results):
    buckets={b:collections.Counter() for b in BINS}
    reasons=collections.Counter()
    geometry=[]
    wall=[]
    full_frames=0
    preview_frames=0
    count=0
    for frame in results:
        count+=1
        status=rows_for(frame)
        meta=next((s["values"] for s in status if s["name"]=="b54/trace/geometry"),{})
        ms=number(meta.get("geometry_ms"))
        if ms is not None:geometry.append(ms)
        wall.append(frame["wall_ms"])
        summary=next((s["values"] for s in status if s["name"]=="b53/frame"),{})
        full_frames+=summary.get("tower_display_metric_full_current")=="true"
        preview_frames+=int(summary.get("b128_metric_rect_supported","0"))>0
        # Inferred display rows are a separate evidence grade, never measured CAD.
        for s in status:
            inferred_ns=s["name"].startswith("b54/inferred_display/")
            if not (inferred_ns or s["name"].startswith("b53/instance/")):
                continue
            v=s["values"]
            b=buckets[distance_bin(v.get("size_audit_median_z_m",v.get("b128_metric_rect_z")))]
            b["instance_rows"]+=1
            if inferred_ns:b["inferred_rows"]+=1
            else:b["ordinary_rows"]+=1
            if v.get("b128_metric_rect_preview")=="true":b["metric_preview"]+=1
            if not inferred_ns and v.get("inferred")=="false" and number(v.get("cad_edge_mm")) is not None:
                b["noninferred_cad"]+=1
            if v.get("b128_metric_rect_reason"):reasons[v["b128_metric_rect_reason"]]+=1
    def stats(xs):
        xs=sorted(xs)
        return {"n":len(xs),"mean":statistics.fmean(xs),"p95":xs[max(0,math.ceil(.95*len(xs))-1)],"max":xs[-1]} if xs else {"n":0}
    return {"frames":count,"distance_bins":{k:dict(v) for k,v in buckets.items()},
            "metric_reasons":dict(reasons),"metric_preview_frames":preview_frames,
            "display_full_metric_frames":full_frames,"geometry_ms":stats(geometry),
            "step_wall_ms":stats(wall),"note":"instance/frame counts, not accuracy; no ground truth"}

def replay(a):
    launch_start=time.monotonic()
    src=dataset_dir(a.dataset)
    manifest=read_json(src/"manifest.json")
    if manifest.get("schema")!=SCHEMA or manifest.get("complete") is not True:
        die("Incomplete or incompatible dataset")
    if sha(src/"frames.sqlite3")!=manifest["frames_sha256"] or sha(src/"camera.yaml")!=manifest["config_sha256"]:
        die("Dataset checksum mismatch")
    commit,exe=verify_build()
    cfg=config(src/"camera.yaml")
    if int(cfg["ROS_DOMAIN_ID"])==int(os.environ.get("B128_REPLAY_DOMAIN","88")):
        die("Replay domain must differ from configured live domain")
    video_flag=os.environ.get("B128_REPLAY_VIDEO","0")
    if video_flag not in ("0","1"):die("B128_REPLAY_VIDEO must be 0 or 1")
    video_enabled=video_flag=="1"
    if video_enabled and not a.label:die("Video replay requires a separate explicit --label")
    label=a.label or commit[:8]
    dest=BASE/"runs"/a.dataset/label
    if dest.exists():die(f"Run exists: {dest}; use another label")
    dest.mkdir(parents=True)
    env=os.environ.copy()
    env.update(cfg)
    env.update({k:os.environ.get(k,v) for k,v in FLAGS.items()})
    # Safety invariants: disable optional runtime bridges and world/IMU
    # dependencies, use only standalone perception, no actuator packages.
    env.update(B53_SHOW_DEBUG="0",B54_TRACK_USE_ODOM="0",B56_ENABLE_IMU="0",
               B54_JITTER_AUDIT="1")
    for k in ("B54_STONE_ENGINE","B54_LOGO_ENGINE","B54_AUX_SESSION","B54_RAW_PREVIEW_SHM","B56_GRAVITY_FRAME"):
        env.pop(k,None)
    env["B123_KPT_ORDER"]=os.environ.get("B123_KPT_ORDER","R9_CAMERA_YAW_CYCLIC")
    digest_path=Path.home()/".config/nvwa/b123_roi.sha256"
    if not env.get("B123_EXPECTED_ROI_SHA256") and digest_path.is_file():
        env["B123_EXPECTED_ROI_SHA256"]=digest_path.read_text().split()[0]
    if env["B56_OBSERVATION_MODE"]!="r9_three_models":
        die("Replay v1 requires recorded R9 three-model configuration")
    engine_hashes={k:sha(Path(env[k])) for k in ("POSE_ENGINE","SEG_ENGINE","B56_ROI_ENGINE")}
    provenance={"schema":SCHEMA,"dataset":a.dataset,"dataset_sha256":manifest["frames_sha256"],
                "config_sha256":manifest["config_sha256"],"commit":commit,"label":label,
                "engine_sha256":engine_hashes,"flags":{k:env[k] for k in FLAGS},
                "roi_order":env["B123_KPT_ORDER"],"roi_expected_sha256":env.get("B123_EXPECTED_ROI_SHA256",""),
                "effective_experiment_env":{k:v for k,v in env.items() if k.startswith(
                    ("B53_","B54_","B56_","B121_","B123_","B128_","B129_","B130_","B131_"))},
                "clock":"recorded acquisition stamps; one frame at a time; NOT live latency",
                "scope":"optical local, no IMU/TF; GPU/geometry wall budgets retained",
                "expected_frames":manifest["frames"],"complete":False,
                "video_mode":video_enabled,"performance_comparable":not video_enabled and env.get("B129_ORACLE_EXPORT")!="1"}
    # Configure the same large-message transport in both processes BEFORE
    # rclpy.init. The override is confined to this replay process tree.
    # No global Fast DDS configuration or live camera changes.
    rmw=os.environ.get("RMW_IMPLEMENTATION","") or "rmw_fastrtps_cpp"
    os.environ["RMW_IMPLEMENTATION"]=rmw
    env["RMW_IMPLEMENTATION"]=rmw
    provenance["rmw_implementation"]=rmw
    if rmw in ("rmw_fastrtps_cpp","rmw_fastrtps_dynamic_cpp"):
        profile=ROOT/"configs/bringup/b128_replay_fastdds.xml"
        if not profile.is_file():die("Missing replay transport profile")
        if os.statvfs("/dev/shm").f_bavail*os.statvfs("/dev/shm").f_frsize < 160*1024*1024:
            die("Replay Fast DDS requires at least 160 MiB free /dev/shm; stop unused applications")
        for target in (os.environ,env):
            target["FASTRTPS_DEFAULT_PROFILES_FILE"]=str(profile)
            target["FASTDDS_DEFAULT_PROFILES_FILE"]=str(profile)
        provenance["fastdds_profile_sha256"]=sha(profile)
    write_json(dest/"run.json",provenance)
    ros=ros_setup()
    rclpy,node,qos,reliable,types,DiagnosticArray,Clock,_,deserialize=ros
    # cfg contains the live ROS_DOMAIN_ID. Never use it in a replay child.
    env["ROS_DOMAIN_ID"]=os.environ["ROS_DOMAIN_ID"]
    env["ROS_LOCALHOST_ONLY"]="1"
    db=sqlite3.connect((src/"frames.sqlite3").as_uri()+"?mode=ro",uri=True)
    proc=None
    results=[]
    trace_by_stamp={}
    waiting_stamp=None
    video_by_stamp={}
    video=None
    def on_video(msg):
        if waiting_stamp is not None and stamp(msg)==waiting_stamp:
            video_by_stamp[waiting_stamp]=msg
    last_stats={}
    last_stats_stamp=None
    trace_seen=collections.Counter()
    last_trace_stamp=None
    last_task_stamp=None
    replay_acks={}
    stage_times=collections.defaultdict(list)
    def on_ack(msg):
        for row in msg.status:
            if row.name in ("b128/replay/clock","b128/replay/info","b128/replay/depth"):
                replay_acks[row.name.rsplit("/",1)[1]]=(stamp(msg),msg.header.frame_id)
    def on_stats(msg):
        nonlocal last_stats,last_stats_stamp
        last_stats_stamp=stamp(msg)
        last_stats={v.key:v.value for row in msg.status for v in row.values}
    def on_task(msg):
        nonlocal last_task_stamp
        last_task_stamp=stamp(msg)
    def on_trace(msg):
        nonlocal last_trace_stamp
        last_trace_stamp=stamp(msg)
        for row in msg.status:
            if row.name.startswith("b54/trace/"):
                trace_seen[row.name]+=1
        if waiting_stamp is None or stamp(msg)!=waiting_stamp:
            return
        if any(s.name=="b54/trace/geometry" for s in msg.status):
            trace_by_stamp[waiting_stamp]=pack_trace(msg)
    def checkpoint(stage, frame_id, rgb_stamp, clock_stamp):
        detail={"stage":stage,"frame_id":frame_id,"rgb_stamp":rgb_stamp,
                "expected_clock_stamp":clock_stamp,"node_clock_stamp":replay_acks.get("clock",(last_stats_stamp,""))[0],
                "last_replay_acks":replay_acks,"acknowledged_frames":len(results),
                "last_trace_stamp":last_trace_stamp,"last_task_stamp":last_task_stamp,
                "trace_counts":dict(trace_seen),"pipeline_stats":last_stats}
        temporary=dest/"last_checkpoint.json.tmp"
        write_json(temporary,detail)
        temporary.replace(dest/"last_checkpoint.json")
        return detail
    def await_ack(stage,expected,i,t,tick,retry=None):
        start=time.monotonic()
        deadline=start+max(5.,a.timeout)
        retry_at=start+.1
        while replay_acks.get(stage)!=expected:
            child_ok(proc,dest/"pipeline.log")
            now=time.monotonic()
            if now>=deadline:
                detail=checkpoint(stage.upper()+"_ACK_TIMEOUT",i,t,tick)
                print(json.dumps(detail,ensure_ascii=False,indent=2),file=sys.stderr)
                die(f"Frame {i}: {stage} ACK timeout, expected {expected}, observed {replay_acks.get(stage)}")
            if retry is not None and now>=retry_at:
                retry()
                retry_at=now+.1
            rclpy.spin_once(node,timeout_sec=min(.01,deadline-now))
        return (time.monotonic()-start)*1000
    try:
        ensure_empty(rclpy,node)
        pubs=[node.create_publisher(typ,topic,reliable) for typ,topic in zip(types,TOPICS)]
        clock=node.create_publisher(Clock,"/clock",reliable)
        sub=node.create_subscription(DiagnosticArray,TRACE,on_trace,reliable)
        ack_sub=node.create_subscription(DiagnosticArray,REPLAY_ACK,on_ack,reliable)
        stats_sub=node.create_subscription(DiagnosticArray,"/br/diagnostics/box_pipeline_stats",on_stats,qos)
        task_sub=node.create_subscription(DiagnosticArray,"/br/diagnostics/b53_task_preview",on_task,qos)
        if video_enabled:
            from b128_replay_video import ReplayVideo
            video=ReplayVideo(dest,manifest["requested_fps"])
            video_sub=node.create_subscription(types[0],VIDEO_TOPIC,on_video,reliable)
            print("VIDEO MODE: visual inspection only; performance measurements are not comparable",flush=True)
        args=[str(exe),"--ros-args","-p","use_sim_time:=true",
              "-p","depth_preview:=true","-p","render_preview:=false","-p","publish_debug_image:=false",
              "-p","replay_reliable_transport:=true","-p","replay_fast_ack:=true",
              "-p","pose_engine_path:="+env["POSE_ENGINE"],"-p","seg_engine_path:="+env["SEG_ENGINE"],
              "-p","pose_confidence:="+env["B53_POSE_CONFIDENCE"],"-p","seg_confidence:="+env["B53_SEG_CONFIDENCE"],
              "-p","preprocess_threads:="+env["B53_PREPROCESS_THREADS"],
              "-p","max_frame_age_s:="+env["B53_MAX_FRAME_AGE"],"-p","rgbd_sync_tolerance_ms:="+env["B53_SYNC_MS"],
              "-p","preview_track_use_odom:=false","-p","preview_use_imu_gravity:=false"]
        if video_enabled:args+=["-p","replay_geometry_video:=true"]
        proc=launch(args,dest/"pipeline.log",env)
        deadline=time.monotonic()+60
        while not (all(p.get_subscription_count()>=1 for p in pubs) and
                   clock.get_subscription_count()>=1 and node.count_publishers(TRACE)>=1 and
                   node.count_publishers("/br/diagnostics/box_pipeline_stats")>=1 and
                   node.count_publishers(REPLAY_ACK)>=1 and
                   (not video_enabled or node.count_publishers(VIDEO_TOPIC)>=1)):
            child_ok(proc,dest/"pipeline.log")
            if time.monotonic()>deadline:die("Pipeline discovery timeout; inspect pipeline.log")
            rclpy.spin_once(node,timeout_sec=.1)
        # Verify the actual vision endpoint, not just a discovery count.
        # A reliable writer can match a best-effort reader, so explicitly
        # reject stale binaries that still use the live QoS.
        from rclpy.qos import ReliabilityPolicy
        for topic in TOPICS:
            endpoints=node.get_subscriptions_info_by_topic(topic)
            vision=[e for e in endpoints if e.node_name=="br_tensorrt_box_pipeline"]
            if not vision or any(e.qos_profile.reliability!=ReliabilityPolicy.RELIABLE for e in vision):
                die(f"Expected reliable pipeline subscriber on {topic}; rebuild")
        provenance["reliable_transport"]=True
        provenance["handshake"]="clock_cache_ack_v2"
        provenance["trace_gzip_level"]=1
        write_json(dest/"run.json",provenance)
        replay_start=time.monotonic()
        progress_at=replay_start
        print(f"Fast replay ready: {manifest['frames']} frames; clock/cache/geometry ACK; no fixed sleep",flush=True)
        with gzip.open(dest/"geometry.jsonl.gz","wt",encoding="utf-8",compresslevel=1) as out:
            for row in db.execute("SELECT * FROM frames ORDER BY id"):
                frame_start=time.monotonic()
                i,t,dt,kt,frame,*blobs=row
                child_ok(proc,dest/"pipeline.log")
                if i!=len(results):die("Dataset frame IDs are not contiguous")
                msgs=[deserialize(zlib.decompress(blob),typ) for blob,typ in zip(blobs,types)]
                if [stamp(m) for m in msgs]!=[t,dt,kt] or msgs[0].header.frame_id!=frame or not valid_triplet(*msgs,manifest["sync_tolerance_ns"]):
                    die(f"Invalid recorded triplet {i}")
                # Keep original timestamps (including relative RGB-D offsets)
                # and hold ROS time until this exact geometry frame finishes.
                tick=max(t,dt,kt)
                cm=Clock()
                cm.clock.sec,cm.clock.nanosec=divmod(tick,10**9)
                waiting_stamp=t
                # Confirm exact simulated time, then the actual successful
                # cache insertion of calibration and depth before sending RGB.
                # Only /clock can be retried: never duplicate sensor input.
                prep_start=time.monotonic()
                clock.publish(cm)
                clock_ms=await_ack("clock",(tick,""),i,t,tick,lambda:clock.publish(cm))
                info_start=time.monotonic()
                pubs[2].publish(msgs[2])
                await_ack("info",(kt,frame),i,t,tick)
                info_ms=(time.monotonic()-info_start)*1000
                depth_start=time.monotonic()
                pubs[1].publish(msgs[1])
                await_ack("depth",(dt,frame),i,t,tick)
                depth_ms=(time.monotonic()-depth_start)*1000
                prep_ms=(time.monotonic()-prep_start)*1000
                start=time.monotonic()
                pubs[0].publish(msgs[0])
                # Optional Humble patch-level API; never resend the same
                # acquisition, since a second RGB callback would duplicate
                # the pipeline work. The geometry ACK remains authoritative.
                if hasattr(pubs[0],"wait_for_all_acked"):
                    from rclpy.duration import Duration
                    if not pubs[0].wait_for_all_acked(Duration(seconds=min(a.timeout,3.))):
                        checkpoint("RGB_DDS_ACK_TIMEOUT",i,t,tick)
                        die(f"Frame {i}: reliable RGB DDS delivery not acknowledged")
                deadline=start+a.timeout
                while t not in trace_by_stamp:
                    child_ok(proc,dest/"pipeline.log")
                    if time.monotonic()>deadline:
                        detail=checkpoint("GEOMETRY_ACK_TIMEOUT",i,t,tick)
                        print(json.dumps(detail,ensure_ascii=False,indent=2),file=sys.stderr)
                        die(f"Frame {i}, stamp {t}: geometry ACK timeout; see last_checkpoint.json and pipeline.log; incomplete run, no silent skip")
                    rclpy.spin_once(node,timeout_sec=.02)
                status=trace_by_stamp.pop(t)
                wall_ms=(time.monotonic()-start)*1000
                summary=next((s["values"] for s in status if s["name"]=="b53/frame"),{})
                if summary.get("rgbd_sync") not in ("EXACT","APPROX"):
                    die(f"Frame {i}: RGB-D not bound: {summary.get('rgbd_sync')}")
                if summary.get("rgbd_calibration_source")!="ACQUISITION":
                    die(f"Frame {i}: calibration was not from recorded acquisition")
                for key,delta in (("rgbd_depth_delta_ms",dt-t),("rgbd_info_delta_ms",kt-t)):
                    value=number(summary.get(key))
                    if value is None or abs(value-delta/1e6)>.011:
                        die(f"Frame {i}: wrong acquisition offset {key}={value} expected {delta/1e6}")
                if video_enabled:
                    # Hold this exact simulated tick until its completed native
                    # geometry panel arrives. Never substitute an older frame.
                    deadline=time.monotonic()+a.timeout
                    while t not in video_by_stamp:
                        child_ok(proc,dest/"pipeline.log")
                        if time.monotonic()>=deadline:
                            checkpoint("VIDEO_ACK_TIMEOUT",i,t,tick)
                            die(f"Frame {i}: missing exact geometry video image")
                        rclpy.spin_once(node,timeout_sec=.02)
                    rendered=video_by_stamp.pop(t)
                    if rendered.header.frame_id!=frame:die(f"Frame {i}: geometry video frame_id mismatch")
                    video.add(i,t,msgs[0],rendered,status)
                result={"frame_id":i,"stamp_ns":t,"frame":frame,"wall_ms":wall_ms,"status":status,
                        "clock_ack_ms":clock_ms,"info_ack_ms":info_ms,"depth_ack_ms":depth_ms,
                        "input_prepare_ms":prep_ms}
                out.write(json.dumps(result,separators=(",",":"))+"\n")
                # Keep only compact scalar metrics for long recordings? The
                # report reads this file at completion, not a full RGB buffer.
                results.append({"frame_id":i,"stamp_ns":t})
                waiting_stamp=None
                checkpoint("GEOMETRY_ACKNOWLEDGED",i,t,tick)
                for key,value in (("clock_ack_ms",clock_ms),("info_ack_ms",info_ms),
                                  ("depth_ack_ms",depth_ms),("input_prepare_ms",prep_ms),
                                  ("frame_cycle_ms",(time.monotonic()-frame_start)*1000)):
                    stage_times[key].append(value)
                now=time.monotonic()
                n=len(results)
                if n==1 or n==manifest["frames"] or now-progress_at>=1.:
                    out.flush()
                    elapsed=max(.001,now-replay_start)
                    rate=n/elapsed
                    eta=(manifest["frames"]-n)/rate
                    print(f"{n}/{manifest['frames']} ({100*n/manifest['frames']:.1f}%) | {rate:.1f} fps | elapsed {elapsed:.1f}s | ETA {eta:.1f}s | prepare {prep_ms:.1f}ms | compute+ACK {wall_ms:.1f}ms",flush=True)
                    progress_at=now
        replay_elapsed=time.monotonic()-replay_start
        if len(results)!=manifest["frames"]:
            die("Frame count mismatch")
        if video_enabled:
            provenance["video"]=video.finish(manifest["frames"])
            provenance["video"]["sha256"]=sha(dest/"replay.mp4")
            provenance["video"]["index_sha256"]=sha(dest/"video_frames.csv")
        with gzip.open(dest/"geometry.jsonl.gz","rt",encoding="utf-8") as fh:
            report=summarize(json.loads(line) for line in fh)
        report["performance_comparable"]=provenance["performance_comparable"]
        if video_enabled:
            report["video"]=provenance["video"]
            report["note"]+="; VIDEO MODE: timing is not a performance baseline"
        report["replay_timing"]={"startup_s":replay_start-launch_start,
                                 "replay_loop_s":replay_elapsed,
                                 "actual_replay_fps":len(results)/max(.001,replay_elapsed),
                                 "stages":{k:{"mean":statistics.mean(v),
                                              "p95":sorted(v)[max(0,math.ceil(.95*len(v))-1)],
                                              "max":max(v)} for k,v in stage_times.items()}}
        write_json(dest/"summary.json",report)
        provenance["complete"]=True
        provenance["processed_frames"]=len(results)
        provenance["geometry_sha256"]=sha(dest/"geometry.jsonl.gz")
        write_json(dest/"run.json",provenance)
        print(f"Complete replay: {dest}\n{json.dumps(report,ensure_ascii=False,indent=2)}")
        # Reporting is a postprocessing pass, excluded from replay timing.
        # A report error must not invalidate the successfully saved trace.
        try:
            from b128_replay_analysis import analyze_run
            analysis=analyze_run(dest)
            print(f"Bottlenecks: {dest/'bottlenecks.md'} | {len(analysis['priorities'])} observed reason categories",flush=True)
        except Exception as exc:
            print(f"Replay complete, analysis failed: {exc}; rerun scripts/b128_replay.sh analyze {a.dataset} {label}",file=sys.stderr)
    finally:
        if video is not None:video.close()
        stop(proc)
        db.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

def compare(a):
    paths=[BASE/"runs"/a.dataset/name for name in (a.before,a.after)]
    ms=[read_json(p/"run.json") for p in paths]
    for p,m in zip(paths,ms):
        if not m.get("complete") or sha(p/"geometry.jsonl.gz")!=m.get("geometry_sha256"):
            die(f"Incomplete or corrupted result: {p}")
    for k in ("dataset_sha256","config_sha256","expected_frames","scope"):
        if ms[0][k]!=ms[1][k]:die(f"Incompatible runs: {k}")
    def ids(p):
        with gzip.open(p/"geometry.jsonl.gz","rt") as f:
            return [(r["frame_id"],r["stamp_ns"]) for r in map(json.loads,f)]
    if ids(paths[0])!=ids(paths[1]):die("Frame identity mismatch")
    summaries=[read_json(p/"summary.json") for p in paths]
    print(f"Dataset {a.dataset}: identical {summaries[0]['frames']} acknowledged input frames")
    for key in ("engine_sha256","flags","roi_expected_sha256","roi_order","effective_experiment_env","rmw_implementation","fastdds_profile_sha256","reliable_transport"):
        if ms[0].get(key)!=ms[1].get(key):
            print(f"WARNING {key} differs; comparison includes that change.")
            if key=="flags":
                print({k:(v,ms[1][key].get(k)) for k,v in ms[0][key].items() if v!=ms[1][key].get(k)})
    print("distance | ordinary rows A/B | noninferred CAD A/B | inferred rows A/B | metric preview A/B")
    for b in BINS:
        v,w=[s["distance_bins"][b] for s in summaries]
        print(b+" | "+" | ".join(f"{v.get(k,0)}/{w.get(k,0)}" for k in
              ("ordinary_rows","noninferred_cad","inferred_rows","metric_preview")))
    perf_ok=all(m.get("performance_comparable",not m.get("video_mode",False)) for m in ms)
    if not perf_ok:print("WARNING: diagnostic/export or video replay present; timing comparison disabled")
    keys=("geometry_ms","step_wall_ms") if perf_ok else ()
    for k in keys+("metric_preview_frames","display_full_metric_frames","metric_reasons"):
        print(k, json.dumps(summaries[0][k]),"->",json.dumps(summaries[1][k]))
    print("handshake",ms[0].get("handshake","legacy_stats_timer"),"->",ms[1].get("handshake","legacy_stats_timer"))
    if perf_ok:print("replay_timing",json.dumps(summaries[0].get("replay_timing")),"->",json.dumps(summaries[1].get("replay_timing")))
    print("Same frames, but instance counts can differ. No ground-truth accuracy or live latency claim.")

def analyze_existing(a):
    from b128_replay_analysis import analyze_run
    dest=BASE/"runs"/a.dataset/a.label
    analyze_run(dest)
    print((dest/"bottlenecks.md").read_text(encoding="utf-8"))

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest="action",required=True)
    p=sub.add_parser("record");p.add_argument("dataset",type=token)
    p.add_argument("--fps",type=int,default=10)
    p.add_argument("--seconds",type=float,default=0)
    p.add_argument("--headless",action="store_true",help="record without the RGB-D preview window")
    p.add_argument("--config",default=str(ROOT/"configs/bringup/b56_r9.yaml"))
    p=sub.add_parser("replay");p.add_argument("dataset",type=token)
    p.add_argument("--label",type=token);p.add_argument("--timeout",type=float,default=8.)
    p=sub.add_parser("compare");p.add_argument("dataset",type=token)
    p.add_argument("before",type=token);p.add_argument("after",type=token)
    p=sub.add_parser("analyze");p.add_argument("dataset",type=token);p.add_argument("label",type=token)
    a=parser.parse_args()
    if a.action=="replay" and (not math.isfinite(a.timeout) or a.timeout<=0):
        die("timeout must be positive")
    {"record":record,"replay":replay,"compare":compare,"analyze":analyze_existing}[a.action](a)

if __name__=="__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Interrupted; incomplete run not eligible for comparison",file=sys.stderr)
        sys.exit(130)
    except Exception as e:
        print(f"[B128 replay] {e}",file=sys.stderr)
        sys.exit(2)
