#!/usr/bin/env python3
"""Read-only B54 startup/runtime audit. Never kills processes or opens a camera."""
import argparse
from collections import Counter
import math
import os
from pathlib import Path
import statistics
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
TOPIC = "/br/diagnostics/b54_aux_preview"
LEGACY_NAMES = {"stone_node", "nvwa_tr_stone", "tr_stone", "meic_logo_pnp",
                "meic_logo_pnp_node", "logo_pnp_node"}

def full_name(name, ns):
    return ns.rstrip("/") + "/" + name

def known_publisher_names(names):
    # Fast DDS graph discovery may initially expose placeholders for an
    # endpoint before its node metadata arrives. Never treat them as a
    # second publisher, and never accept an unknown-only endpoint.
    return {name for name in names if name not in {
        "_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_",
        "/_NODE_NAMESPACE_UNKNOWN_/_NODE_NAME_UNKNOWN_"}}

def publisher_identity_ok(by_gid, expected):
    return len(by_gid) == 1 and known_publisher_names(next(iter(by_gid.values()))) == {expected}

def settings(mode):
    import yaml
    cfg = yaml.safe_load((ROOT / "configs/bringup/b54_aux_vision.yaml").read_text())
    if mode == "verify-rgb":
        domain = cfg.get("rgb_camera", {}).get("ros_domain_id", 21)
        expected = "/br_b54_rgb_aux"
    else:
        camera = yaml.safe_load((ROOT / "configs/bringup/b54_camera.yaml").read_text())
        domain = camera["ros_domain_id"]
        expected = "/br_tensorrt_box_pipeline"
    models = {name: str((ROOT / cfg[name]["engine"]).resolve())
              for name in ("stone", "logo") if cfg[name]["enabled"]}
    return domain, expected, models

def rejection_reason(data, path):
    # Keep the strict original predicate, but distinguish failure categories.
    if data.get("backend") != "TensorRT":
        return "backend_mismatch"
    if data.get("stage") != "detect" or data.get("preview_only") != "true":
        return "record_contract"
    if not data.get("session"):
        return "missing_session"
    if data.get("engine_path") != path:
        return "engine_mismatch"
    if data.get("error") == "true":
        if data.get("error_code") == "GPU_ADMISSION_TIMEOUT" and data.get("gpu_verified") == "false":
            return "admission_skip"
        return "runtime_error"
    if data.get("gpu_verified") != "true":
        return "gpu_not_verified"
    try:
        if int(data["gpu_count"]) <= 0:
            return "invalid_gpu_count"
    except (ValueError, KeyError, TypeError):
        return "invalid_gpu_count"
    try:
        gpu = float(data["gpu_ms"])
        if not math.isfinite(gpu) or gpu <= 0:
            return "invalid_gpu_timing"
    except (ValueError, KeyError, TypeError):
        return "invalid_gpu_timing"
    return None

def valid_record(data, path):
    return rejection_reason(data, path) is None

def metric(rows, name):
    values = []
    for r in rows:
        try:
            v = float(r[name])
            if math.isfinite(v):
                values.append(v)
        except (ValueError, KeyError):
            pass
    if not values:
        return "--"
    values.sort()
    return f"{statistics.median(values):.2f}/{values[math.ceil(.95*len(values))-1]:.2f}"

def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["verify", "verify-rgb"])
    p.add_argument("--preflight", action="store_true")
    p.add_argument("--seconds", type=float, default=6.0)
    args = p.parse_args()
    domain, expected, models = settings(args.mode)
    if not models:
        print("[B54] No enabled auxiliary models", file=sys.stderr)
        return 2
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    rclpy.init()
    node = rclpy.create_node("b54_runtime_audit_" + str(os.getpid()))
    samples = {name: {} for name in models}
    rejected = {name: 0 for name in models}
    skipped = {name: 0 for name in models}
    reject_reasons = {name: Counter() for name in models}
    reject_examples = {name: {} for name in models}
    sessions = set()
    by_gid = {}
    legacy = set()
    box_samples = []
    gpu_process = None

    def on_box(msg):
        for status in msg.status:
            if status.name == 'br_tensorrt_box_pipeline':
                box_samples.append({v.key: v.value for v in status.values})

    def on_msg(msg):
        for s in msg.status:
            name = s.name
            if name not in samples:
                continue
            data = {v.key: v.value for v in s.values}
            if data.get("stage") != "detect":
                continue
            reason = rejection_reason(data, models[name])
            if reason == "admission_skip":
                skipped[name] += 1
                sessions.add(data["session"])
                continue
            if reason is not None:
                rejected[name] += 1
                reject_reasons[name][reason] += 1
                details = (data.get("measurement_reason") or s.message or "(no detail)")
                details = " ".join(str(details).split())[:300]
                key = (reason, details)
                examples = reject_examples[name]
                if key in examples or len(examples) < 8:
                    examples[key] = examples.get(key, 0) + 1
                continue
            session = data["session"]
            sessions.add(session)
            samples[name][(session, int(data["gpu_count"]))] = (time.monotonic(), data)

    try:
        sub = node.create_subscription(DiagnosticArray, TOPIC, on_msg,
            QoSProfile(depth=30, reliability=ReliabilityPolicy.BEST_EFFORT))
        if not args.preflight and args.mode == 'verify':
            box_sub = node.create_subscription(DiagnosticArray, '/br/diagnostics/box_pipeline_stats', on_box,
                QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        if not args.preflight:
            try:
                gpu_process = subprocess.Popen(['nvidia-smi','--query-gpu=index,memory.used,memory.free,memory.total,utilization.gpu,temperature.gpu','--format=csv,noheader,nounits','-l','1'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
            except OSError:
                print('[B54] nvidia-smi unavailable; GPU memory sampling skipped')
        duration = 1.5 if args.preflight else max(2., min(30., args.seconds))
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.10)
            for e in node.get_publishers_info_by_topic(TOPIC):
                by_gid.setdefault(bytes(e.endpoint_gid), set()).add(full_name(e.node_name, e.node_namespace))
            legacy.update(full_name(n, ns) for n, ns in node.get_node_names_and_namespaces()
                          if n in LEGACY_NAMES)
        publishers = set().union(*by_gid.values()) if by_gid else set()
        print(f"[B54] ROS domain={domain} expected publisher={expected}")
        if legacy:
            print("[B54] Legacy CPU-route node names found in this domain: " + ", ".join(sorted(legacy)))
            print("[B54] Stop the old launch in its own terminal; no process was killed.")
            return 1
        if args.preflight:
            if by_gid:
                print("[B54] Auxiliary publisher already exists: " + ", ".join(sorted(publishers)))
                return 1
            print("[B54] Preflight graph clear (discovery snapshot; not a guarantee about other domains).")
            return 0
        print("[B54] Observed publishers: " + (", ".join(sorted(publishers)) or "none"))
        print(f"[B54] Publisher endpoints observed={len(by_gid)} sessions={len(sessions)}")
        identity_ok = publisher_identity_ok(by_gid, expected)
        if publishers != known_publisher_names(publishers):
            print("[B54] DDS discovery placeholder observed; evaluated by endpoint GID, not as an extra node.")
        if not identity_ok:
            print("[B54] Publisher identity mismatch or unresolved endpoint")
        if len(sessions) != 1:
            print("[B54] Expected exactly one verified runtime session")
        ok = identity_ok and len(sessions) == 1
        delivery_ok = True
        for name, records in samples.items():
            ordered = sorted(records.values(), key=lambda r: r[0])
            rows = [r[1] for r in ordered]
            counters = [int(r["gpu_count"]) for r in rows]
            rate = ((max(counters)-min(counters))/(ordered[-1][0]-ordered[0][0])
                    if len(ordered)>1 and ordered[-1][0]>ordered[0][0] else 0.)
            passed = len(set(counters)) >= 2 and rejected[name] == 0
            ok = ok and passed and rejected[name] == 0
            print(f"[{name}] {'PASS' if passed else 'FAIL'} engine={models[name]}")
            delivery_ok = delivery_ok and skipped[name] == 0 and passed
            print(f"  verified frames={len(rows)} rejected={rejected[name]} admission_skipped={skipped[name]} counter rate={rate:.1f} Hz")
            print(f"  admission budget ms={rows[-1].get('gpu_admission_ms','unknown') if rows else 'unknown'}")
            if rejected[name]:
                print("  rejection categories: " + ", ".join(f"{k}={v}" for k,v in reject_reasons[name].most_common()))
                for (reason, detail), count in reject_examples[name].items():
                    print(f"  rejection example [{reason}] x{count}: {detail}")
            print("  p50/p95 ms: pre=" + metric(rows,"pre_ms") +
                  " TRT=" + metric(rows,"trt_ms") + " GPU stream=" + metric(rows,"gpu_ms") +
                  " lock wait=" + metric(rows,"gpu_wait_ms") + " decode=" + metric(rows,"decode_ms"))
            print("  stamp-to-detect=" + metric(rows,"acquisition_age_ms") + " queue=" + metric(rows,"detect_queue_ms") + " enqueue=" + metric(rows,"enqueue_ms"))
            print("  stamp-to-aux-input=" + metric(rows,"input_age_ms") + " aux-input-to-detect=" + metric(rows,"aux_elapsed_ms") + " dispatch-wait=" + metric(rows,"dispatch_wait_ms"))
            if rows:
                print("  load shedding=" + rows[-1].get("rate_limited","unknown") + " cuda_graph=" + rows[-1].get("cuda_graph","unknown"))
                print("  dropped during sample: " + ", ".join(k+"="+str(int(rows[-1].get(k,"0"))-int(rows[0].get(k,"0"))) for k in ("input_overwritten","input_busy","detect_overwritten","geometry_overwritten")))
        if args.mode == "verify":
            if box_samples:
                print("[Box] samples="+str(len(box_samples))+" camera/pose/seg FPS median/p95: "+ " / ".join(metric(box_samples,k) for k in ("camera_input_fps","pose_completed_fps","seg_completed_fps")))
                print("[Box] Pose/Seg GPU lock wait median/p95 ms: "+metric(box_samples,"pose_gpu_wait_ms")+" / "+metric(box_samples,"seg_gpu_wait_ms"))
                print("[Box] rolling wall P95 ms: Pose="+box_samples[-1].get("pose_wall_p95_ms","--")+" Seg="+box_samples[-1].get("seg_wall_p95_ms","--"))
            else:
                print("[Box] No live stats; four-model performance not verified")
                ok=False
        if gpu_process is not None:
            gpu_process.terminate()
            try:
                output,_=gpu_process.communicate(timeout=2)
            except subprocess.TimeoutExpired:
                gpu_process.kill();output,_=gpu_process.communicate()
            gpu_process=None
            by_gpu={}
            for line in output.splitlines():
                try:
                    idx,used,free,total,util,temp=map(int,line.split(","));by_gpu.setdefault(idx,[]).append((used,free,total,util,temp))
                except ValueError:
                    pass
            for idx,values in sorted(by_gpu.items()):
                print(f"[GPU {idx}] sampled={len(values)} peak used={max(v[0] for v in values)} MiB min free={min(v[1] for v in values)} MiB total={values[-1][2]} MiB peak util={max(v[3] for v in values)}% peak temp={max(v[4] for v in values)} C")
            if not by_gpu: print("[GPU] No valid memory samples")
        print("[B54] " + ("LIVE_TENSORRT_VERIFIED" if ok else "LIVE_TENSORRT_NOT_VERIFIED"))
        print("[B54] " + ("NO_OBSERVED_ADMISSION_SKIPS" if delivery_ok else "FRAME_DELIVERY_CHECK_FAILED"))
        return 0 if ok and delivery_ok else 1
    finally:
        if gpu_process is not None:
            gpu_process.terminate()
            try: gpu_process.communicate(timeout=2)
            except subprocess.TimeoutExpired: gpu_process.kill();gpu_process.communicate()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    sys.exit(main())
