#!/usr/bin/env python3
"""Read-only C live probe. CameraInfo is a lightweight proxy, not exposure ground truth."""
import argparse
from bisect import bisect_left
from collections import Counter
import json
import math
import os
import time

def stamp(msg):
    return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec

def stats(values):
    if not values:
        return None
    a=sorted(values)
    return {"p50": a[(len(a)-1)//2], "p95":a[math.ceil(.95*len(a))-1], "min":a[0], "max":a[-1]}

def bracket(camera, odom):
    """Post-observation coverage; no extrapolation and no clock rollback crossing."""
    if any(b<=a for a,b in zip(odom,odom[1:])) or any(b<=a for a,b in zip(camera,camera[1:])):
        return {"status":"NON_MONOTONIC", "coverage":None}
    gaps=[]
    for x in camera:
        i=bisect_left(odom,x)
        if i<len(odom) and odom[i]==x:
            gaps.append(0.)
        elif 0<i<len(odom) and odom[i]-odom[i-1]<=180_000_000:
            gaps.append((odom[i]-odom[i-1])/1e6)
    return {"status":"MEASURED_PROXY" if camera and odom else "UNKNOWN", "coverage":len(gaps)/len(camera) if camera and odom else None, "gap_ms":stats(gaps)}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seconds",type=float,default=20)
    a=p.parse_args()
    if not 2<=a.seconds<=120: p.error("seconds must be 2..120")
    os.environ["ROS_DOMAIN_ID"]="21"
    os.environ["ROS_LOCALHOST_ONLY"]="1"
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CameraInfo, Imu
    from nvwa_interfaces.msg import LocalizationHealth, RegistrationEvidence
    from diagnostic_msgs.msg import DiagnosticArray
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time
    rclpy.init()
    n=rclpy.create_node("c_joint_probe_"+str(os.getpid()))
    tf=Buffer()
    listener=TransformListener(tf,n)
    streams={}
    health=Counter()
    reg=[]
    track=Counter()
    frames=Counter()
    tf_counts=Counter()
    def cb(msg,name):
        ts=stamp(msg)
        now=n.get_clock().now().nanoseconds
        streams.setdefault(name,[]).append((ts,now,time.monotonic_ns()))
        frames[(name,msg.header.frame_id,getattr(msg,"child_frame_id",""))]+=1
        if name=="camera" and ts>0 and msg.header.frame_id:
            try:
                tf.lookup_transform("odom",msg.header.frame_id,Time.from_msg(msg.header.stamp))
                tf_counts["navigation_tf_present"]+=1
            except Exception:
                tf_counts["navigation_tf_missing"]+=1
    subs=[n.create_subscription(typ,topic,lambda m,key=key:cb(m,key),qos_profile_sensor_data) for typ,topic,key in [
      (CameraInfo,"/br/wrist/color/camera_info","camera"),(Odometry,"/aft_mapped_to_init","raw_lio"),
      (Odometry,"/lidar_odometry","lidar_odometry"),(Odometry,"/odometry","odometry"),
      (Imu,"/livox/imu","imu")]]
    def on_health(m):
        cb(m,"health")
        health[(m.state,m.odom_valid,m.global_pose_valid,m.uncertainty_complete,m.reason)]+=1
    def on_reg(m):
        cb(m,"registration")
        reg.append((m.registration_epoch,m.registration_sequence,m.prior_map_id))
    def on_diag(m):
        for st in m.status:
            if st.name=="b53/frame":
                d={x.key:x.value for x in st.values}
                track[(d.get("c_pose_reason","NO_C_DIAGNOSTIC"),d.get("c_pose_reference_frame","UNKNOWN"))]+=1
    subs += [n.create_subscription(LocalizationHealth,"/br/localization/health",on_health,10),
             n.create_subscription(RegistrationEvidence,"/br/localization/registration_evidence",on_reg,10),
             n.create_subscription(DiagnosticArray,"/br/diagnostics/b53_task_preview",on_diag,qos_profile_sensor_data)]
    start=time.monotonic()
    try:
        while time.monotonic()-start<a.seconds:
            rclpy.spin_once(n,timeout_sec=.05)
        report={}
        for key,rows in streams.items():
            report[key]={"samples":len(rows),"arrival_hz":(len(rows)-1)/((rows[-1][2]-rows[0][2])/1e9) if len(rows)>1 and rows[-1][2]>rows[0][2] else None,
             "header_age_ms":stats([(x[1]-x[0])/1e6 for x in rows if x[0]>0]),
             "nonincreasing":sum(y[0]<=x[0] for x,y in zip(rows,rows[1:]))}
        print(json.dumps({"streams":report,"frames":{str(k):v for k,v in frames.items()},
            "posthoc_camera_info_lio_bracket":bracket([x[0] for x in streams.get("camera",[])],[x[0] for x in streams.get("raw_lio",[])]),
            "navigation_tf_diagnostic_only":dict(tf_counts),"localization_health":{str(k):v for k,v in health.items()},
            "registration_last":reg[-1] if reg else "UNKNOWN","registration_sessions":sorted({(e,m) for e,_,m in reg}),
            "actual_b54_c_tracking_diagnostics":{str(k):v for k,v in track.items()},
            "physical_accuracy":"NOT_RUN","global_certification":"NOT_EVALUATED","gravity":"UNVERIFIED",
            "note":"Posthoc coverage is not real-time success; header age is not physical latency."},ensure_ascii=False,indent=2))
        return 0 if all(streams.get(k) for k in ("camera","raw_lio","imu","health","odometry")) else 1
    finally:
        n.destroy_node()
        rclpy.shutdown()

if __name__=="__main__":
    raise SystemExit(main())
