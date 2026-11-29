#!/usr/bin/env python3
"""Read-only camera timestamp probe. CameraInfo + metadata only, no RGB copies."""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import statistics
import time

def summary(values):
    if not values:
        return "--"
    v=sorted(values)
    return f"p50={statistics.median(v):.2f} p95={v[math.ceil(.95*len(v))-1]:.2f} min={v[0]:.2f} max={v[-1]:.2f}"

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seconds",type=float,default=20)
    p.add_argument("--camera",default="/br/wrist")
    p.add_argument("--domain",type=int)
    a=p.parse_args()
    if a.domain is None:
        import yaml
        root=Path(__file__).resolve().parents[1]
        a.domain=yaml.safe_load((root/"configs/bringup/b54_camera.yaml").read_text())["ros_domain_id"]
    os.environ["ROS_DOMAIN_ID"]=str(a.domain)
    import rclpy
    from sensor_msgs.msg import CameraInfo
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init()
    node=rclpy.create_node("b54_camera_timing_"+str(os.getpid()))
    streams={k:[] for k in ("color","depth","aligned_depth_to_color")}
    domains=Counter()
    metadata_example={}
    subs=[]
    def record(msg,key):
        arrival=node.get_clock().now().nanoseconds
        steady=time.monotonic_ns()
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if stamp>0:
            streams[key].append((stamp,arrival,steady))
    def metadata(msg):
        try:
            data=json.loads(msg.json_data)
            domains[str(data.get("clock_domain",data.get("timestamp_domain","not reported")))]+=1
            if not metadata_example:
                metadata_example.update(data)
        except (ValueError,TypeError,AttributeError):
            domains["unparsed"]+=1
    try:
        base=a.camera.rstrip("/")
        for key in streams:
            subs.append(node.create_subscription(CameraInfo,base+"/"+key+"/camera_info",
                lambda msg,key=key:record(msg,key),qos_profile_sensor_data))
        try:
            from realsense2_camera_msgs.msg import Metadata
            subs.append(node.create_subscription(Metadata,base+"/color/metadata",metadata,qos_profile_sensor_data))
        except ImportError:
            print("[camera] Metadata message package unavailable; CameraInfo only")
        deadline=time.monotonic()+max(2.,min(60.,a.seconds))
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
        for key,rows in streams.items():
            print(f"[{key}] samples={len(rows)}")
            if not rows: continue
            print("  header age at subscriber ms: "+summary([(r[1]-r[0])/1e6 for r in rows]))
            print("  header period ms: "+summary([(b[0]-a[0])/1e6 for a,b in zip(rows,rows[1:])]))
            print("  monotonic arrival period ms: "+summary([(b[2]-a[2])/1e6 for a,b in zip(rows,rows[1:])]))
            print("  non-increasing header stamps: "+str(sum(b[0]<=a[0] for a,b in zip(rows,rows[1:]))))
        print("[color metadata] domains="+str(dict(domains)))
        if metadata_example:
            print("  first record (native units, not assumed to share clock): "+json.dumps(metadata_example,ensure_ascii=False))
        print("CameraInfo arrival is a lightweight proxy, not RGB callback or physical exposure latency.")
        print("Header age alone cannot identify absolute clock offset vs constant physical delay.")
        return 0 if streams["color"] else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=="__main__":
    raise SystemExit(main())
