#!/usr/bin/env python3
"""Read-only B54 startup/runtime audit. Never kills processes or opens a camera."""
import argparse
import math
import os
from pathlib import Path
import statistics
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
TOPIC = "/br/diagnostics/b54_aux_preview"
LEGACY_NAMES = {"stone_node", "nvwa_tr_stone", "tr_stone", "meic_logo_pnp",
                "meic_logo_pnp_node", "logo_pnp_node"}

def full_name(name, ns):
    return ns.rstrip("/") + "/" + name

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

def valid_record(data, path):
    if (data.get("backend") != "TensorRT" or data.get("gpu_verified") != "true"
            or data.get("error") == "true" or not data.get("session")
            or data.get("stage") != "detect" or data.get("preview_only") != "true"):
        return False
    if data.get("engine_path") != path:
        return False
    try:
        count = int(data["gpu_count"])
        gpu = float(data["gpu_ms"])
        return count > 0 and math.isfinite(gpu) and gpu > 0
    except (ValueError, KeyError):
        return False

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
    sessions = set()
    publishers = set()
    endpoints = set()
    legacy = set()

    def on_msg(msg):
        for s in msg.status:
            name = s.name
            if name not in samples:
                continue
            data = {v.key: v.value for v in s.values}
            if data.get("stage") != "detect":
                continue
            if not valid_record(data, models[name]):
                rejected[name] += 1
                continue
            session = data["session"]
            sessions.add(session)
            samples[name][(session, int(data["gpu_count"]))] = (time.monotonic(), data)

    try:
        sub = node.create_subscription(DiagnosticArray, TOPIC, on_msg,
            QoSProfile(depth=30, reliability=ReliabilityPolicy.BEST_EFFORT))
        duration = 1.5 if args.preflight else max(2., min(30., args.seconds))
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.10)
            for e in node.get_publishers_info_by_topic(TOPIC):
                publishers.add(full_name(e.node_name, e.node_namespace))
                endpoints.add(bytes(e.endpoint_gid))
            legacy.update(full_name(n, ns) for n, ns in node.get_node_names_and_namespaces()
                          if n in LEGACY_NAMES)
        print(f"[B54] ROS domain={domain} expected publisher={expected}")
        if legacy:
            print("[B54] Legacy CPU-route node names found in this domain: " + ", ".join(sorted(legacy)))
            print("[B54] Stop the old launch in its own terminal; no process was killed.")
            return 1
        if args.preflight:
            if publishers:
                print("[B54] Auxiliary publisher already exists: " + ", ".join(sorted(publishers)))
                return 1
            print("[B54] Preflight graph clear (discovery snapshot; not a guarantee about other domains).")
            return 0
        print("[B54] Observed publishers: " + (", ".join(sorted(publishers)) or "none"))
        print(f"[B54] Publisher endpoints observed={len(endpoints)} sessions={len(sessions)}")
        ok = publishers == {expected} and len(endpoints) == 1 and len(sessions) == 1
        for name, records in samples.items():
            ordered = sorted(records.values(), key=lambda r: r[0])
            rows = [r[1] for r in ordered]
            counters = [int(r["gpu_count"]) for r in rows]
            rate = ((max(counters)-min(counters))/(ordered[-1][0]-ordered[0][0])
                    if len(ordered)>1 and ordered[-1][0]>ordered[0][0] else 0.)
            passed = len(set(counters)) >= 2 and rejected[name] == 0
            ok = ok and passed and rejected[name] == 0
            print(f"[{name}] {'PASS' if passed else 'FAIL'} engine={models[name]}")
            print(f"  verified frames={len(rows)} rejected={rejected[name]} counter rate={rate:.1f} Hz")
            print("  p50/p95 ms: pre=" + metric(rows,"pre_ms") +
                  " TRT=" + metric(rows,"trt_ms") + " GPU stream=" + metric(rows,"gpu_ms") +
                  " lock wait=" + metric(rows,"gpu_wait_ms") + " decode=" + metric(rows,"decode_ms"))
            if rows:
                print("  load shedding=" + rows[-1].get("rate_limited","unknown"))
        print("[B54] " + ("LIVE_TENSORRT_VERIFIED" if ok else "LIVE_TENSORRT_NOT_VERIFIED"))
        return 0 if ok else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    sys.exit(main())
