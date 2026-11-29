#!/usr/bin/env python3
"""Desk-only diagnostics; raw RGB header stream, bounded live outcomes and posthoc coverage."""
import argparse
from bisect import bisect_left
from collections import Counter
import json, math, os, time
from pathlib import Path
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


def fixed_metrics(points):
    if len(points)<3:return None
    mean=[sum(p[i] for p in points)/len(points) for i in range(3)]
    errors=[math.sqrt(sum((p[i]-mean[i])**2 for i in range(3))) for p in points]
    return {"count":len(points),"mean_m":mean,"rms_about_mean_m":math.sqrt(sum(x*x for x in errors)/len(errors)),
            "p95_about_mean_m":stats(errors)["p95"],"scope":"repeatability only, not absolute accuracy"}
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seconds",type=float,default=20)
    p.add_argument("--out",type=Path)
    p.add_argument("--fixed-track",help="explicit local calibration epoch:track ID of a physically fixed target")
    a=p.parse_args()
    if not 2<=a.seconds<=120:p.error("seconds must be 2..120")
    os.environ["ROS_DOMAIN_ID"]="21";os.environ["ROS_LOCALHOST_ONLY"]="1"
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Header,String
    from livox_ros_driver2.msg import CustomMsg
    from nvwa_interfaces.msg import LocalizationHealth,RegistrationEvidence
    rclpy.init();n=rclpy.create_node("c_joint_probe_"+str(os.getpid()))
    start=time.monotonic();end=start+a.seconds;start_ns=time.monotonic_ns()
    streams={};frames=Counter();results={};spatial=[];snapshots=[];health=Counter();reg=[]
    def cb(m,key,header=False):
        if time.monotonic()>end:return
        h=m if header else m.header
        ts=h.stamp.sec*10**9+h.stamp.nanosec
        streams.setdefault(key,[]).append((ts,n.get_clock().now().nanoseconds,time.monotonic_ns(),h.frame_id))
        frames[(key,h.frame_id,getattr(m,"child_frame_id",""))]+=1
    def on_result(m):
        try:d=json.loads(m.data)
        except ValueError:return
        if d.get("kind")=="rgb":results[(d.get("stamp"),d.get("source_frame"))]=d
        elif d.get("kind")=="spatial":spatial.append(d)
    def on_summary(m):
        try:snapshots.append(json.loads(m.data))
        except ValueError:pass
    def on_health(m):
        cb(m,"health");health[(m.state,m.odom_valid,m.global_pose_valid,m.uncertainty_complete,m.reason)]+=1
    def on_reg(m):
        cb(m,"registration");reg.append((m.registration_epoch,m.registration_sequence,m.prior_map_id))
    subs=[n.create_subscription(Header,topic,lambda m,k=key:cb(m,k,True),qos_profile_sensor_data) for topic,key in [
        ("/br/c_joint/rgb_header","rgb"),("/br/c_joint/depth_header","depth")]]
    subs += [n.create_subscription(typ,topic,lambda m,k=key:cb(m,k),qos_profile_sensor_data) for typ,topic,key in [
        (Odometry,"/aft_mapped_to_init","raw_lio"),(Imu,"/livox/imu","imu"),(CustomMsg,"/livox/lidar","lidar")]]
    subs += [n.create_subscription(String,"/br/c_joint/spatial_result",on_result,100),
        n.create_subscription(String,"/br/c_joint/spatial_counters",on_summary,10),
        n.create_subscription(LocalizationHealth,"/br/localization/health",on_health,10),
        n.create_subscription(RegistrationEvidence,"/br/localization/registration_evidence",on_reg,10)]
    try:
        while time.monotonic()<end+.20:rclpy.spin_once(n,timeout_sec=.02)
        report={}
        for key,rows in streams.items():
            report[key]={"samples":len(rows),"arrival_hz":(len(rows)-1)/((rows[-1][2]-rows[0][2])/1e9) if len(rows)>1 and rows[-1][2]>rows[0][2] else None,
                "header_age_ms":stats([(x[1]-x[0])/1e6 for x in rows if x[0]>0]),
                "nonincreasing":sum(y[0]<=x[0] for x,y in zip(rows,rows[1:])),"window_span_s":(rows[-1][2]-rows[0][2])/1e9,"start_delay_s":(rows[0][2]-start_ns)/1e9,"end_gap_s":max(0.,a.seconds-(rows[-1][2]-start_ns)/1e9)}
        rgb=streams.get("rgb",[])
        keys={(x[0],x[3]) for x in rgb}
        last=snapshots[-1] if snapshots else {};first=snapshots[0] if snapshots else {}
        same_session=bool(last and first and last.get("session_id")==first.get("session_id") and last.get("evidence_mode")=="LIVE")
        matching=[d for key,d in results.items() if key in keys and d.get("session_id")==last.get("session_id") and d.get("evidence_mode")=="LIVE"]
        valid=[d for d in matching if d.get("valid") is True]
        reasons=Counter(d.get("reason","UNKNOWN") for d in matching)
        wait=stats([d["wait_ms"] for d in valid])
        sv=[d for d in spatial if d.get("valid") is True and (d.get("stamp"),d.get("source_frame")) in keys and d.get("session_id")==last.get("session_id") and d.get("evidence_mode")=="LIVE" and d.get("targets")]
        delta={k:v-first.get(k,0) for k,v in last.items() if type(v) is int and k!="pending" and type(first.get(k,0)) is int and v>=first.get(k,0)}
        groups={}
        if a.fixed_track:
            for d in sv:
                for x in d["targets"]:
                    if x["track_id"]==a.fixed_track:groups.setdefault((d["session_id"],d["epoch"],d["calibration_version"]),[]).append(x["center_m"])
        live=dict(rgb_total=len(rgb),rgb_valid=len(valid),spatial_valid=len(sv),calibration_valid=last.get("calibration_valid") is True,
            healthy_at_end=same_session and last.get("healthy_at_end") is True,wait_p95_ms=wait["p95"] if wait else 1e9)
        output=dict(window_seconds=a.seconds,streams=report,frames={str(k):v for k,v in frames.items()},sensor_counts={k:len(v) for k,v in streams.items()},
            posthoc_rgb_lio_bracket=bracket([x[0] for x in rgb],[x[0] for x in streams.get("raw_lio",[])]),
            live=live,live_coverage=len(valid)/len(rgb) if rgb else None,live_result_missing=max(0,len(rgb)-len(matching)),
            live_immediate=reasons.get("IMMEDIATE",0),live_waited=reasons.get("WAITED",0),live_reasons=dict(reasons),wait_ms=wait,
            counter_window_delta=delta,counter_last=last,localization_health={str(k):v for k,v in health.items()},
            registration_last=reg[-1] if reg else "UNKNOWN",fixed_target_repeatability={str(k):fixed_metrics(v) for k,v in groups.items()},fixed_target_samples_m={str(k):v for k,v in groups.items()},
            physical_accuracy="NOT_RUN",global_certification="NOT_EVALUATED",gravity="UNVERIFIED",
            note="Coverage denominator is RGB headers received by probe; missing result counts against coverage. Posthoc ignores arrival deadlines; header age is not physical latency. Fixed target must be independently confirmed stationary; groups never span LIO epochs.")
        if a.out:a.out.write_text(json.dumps(output,indent=2,allow_nan=False))
        print(json.dumps(output,indent=2,allow_nan=False))
        return 0 if all(streams.get(k) for k in ("rgb","depth","raw_lio","imu","lidar","health")) else 1
    finally:n.destroy_node();rclpy.shutdown()
if __name__=="__main__":raise SystemExit(main())
