#!/usr/bin/env python3
"""C-only sidecar: receive headers and observed optical centers, never image payloads."""
import json
import os
import time
import uuid
from c_joint_fusion_core import Fusion, unit

def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Header, String
    from nav_msgs.msg import Odometry
    from nvwa_interfaces.msg import LocalizationHealth
    from diagnostic_msgs.msg import DiagnosticArray
    rclpy.init()
    n=rclpy.create_node("c_joint_spatial")
    def ns(m): return m.sec*10**9+m.nanosec
    def now(): return n.get_clock().now().nanoseconds
    def tick(): return time.monotonic_ns()
    raw=os.environ.get("B54_C_CALIBRATION","").split()
    cal=None
    if len(raw)==9:
        try: cal=dict(frame=raw[0],version=raw[1],t=tuple(map(float,raw[2:5])),q=unit(tuple(map(float,raw[5:9]))))
        except ValueError: pass
    f=Fusion(cal)
    session_id=str(uuid.uuid4())
    replay=os.environ.get("C_JOINT_REPLAY")=="1"
    pub=n.create_publisher(String,"/br/c_joint/spatial_result",100)
    summary=n.create_publisher(String,"/br/c_joint/spatial_counters",10)
    def emit(results):
        for x in results:
            x["session_id"]=session_id
            x["calibration_version"]=cal["version"] if cal else "UNKNOWN"
            x["execution_authorized"]=False
            x["physical_accuracy"]="NOT_RUN"
            x["evidence_mode"]="REPLAY_NOT_LIVE" if replay else "LIVE"
            x["gravity_status"]="UNVERIFIED"
            msg=String();msg.data=json.dumps(x,allow_nan=False);pub.publish(msg)
    def rgb(m): emit(f.enqueue("rgb",ns(m.stamp),m.frame_id,tick(),now()))
    def odom(m):
        p=m.pose.pose.position;q=m.pose.pose.orientation
        emit(f.odom(ns(m.header.stamp),tick(),now(),m.header.frame_id,m.child_frame_id,(p.x,p.y,p.z),(q.x,q.y,q.z,q.w)))
    def health(m): emit(f.health_update(ns(m.header.stamp),tick(),m.odom_valid,now()))
    local_epoch=None
    def geometry(m):
        nonlocal local_epoch
        targets=[]
        for row in m.status:
            d={v.key:v.value for v in row.values}
            if d.get("c_observed_optical_center_m") and d.get("track_id"):
                try:
                    p=tuple(map(float,d["c_observed_optical_center_m"].split(",")))
                    if len(p)==3 and all(__import__("math").isfinite(x) for x in p):
                        epoch=d.get("local_calibration_epoch")
                        if local_epoch is not None and epoch!=local_epoch: emit(f.reset("OPTICAL_CALIBRATION_CHANGED",tick()))
                        local_epoch=epoch
                        targets.append((str(epoch)+":"+d["track_id"],p))
                except ValueError: pass
        if targets: emit(f.enqueue("spatial",ns(m.header.stamp),m.header.frame_id,tick(),now(),targets))
    subs=[n.create_subscription(Header,"/br/c_joint/rgb_header",rgb,qos_profile_sensor_data),
          n.create_subscription(Odometry,"/aft_mapped_to_init",odom,qos_profile_sensor_data),
          n.create_subscription(LocalizationHealth,"/br/localization/health",health,10),
          n.create_subscription(DiagnosticArray,"/br/c_joint/optical_targets",geometry,qos_profile_sensor_data)]
    def timer(): emit(f.drain(now(),tick()))
    def report():
        msg=String();msg.data=json.dumps(dict(f.counters,session_id=session_id,epoch=f.epoch,pending=len(f.pending),calibration_valid=cal is not None,evidence_mode="REPLAY_NOT_LIVE" if replay else "LIVE",healthy_at_end=f.healthy(now(),tick()),mode="CAMERA_INIT" if f.last_mode else "OPTICAL_LOCAL",reference_frame="camera_init" if f.last_mode else None))
        summary.publish(msg)
    # Wall/steady timers keep deadlines bounded even when simulation clock pauses.
    from rclpy.clock import Clock, ClockType
    steady=Clock(clock_type=ClockType.STEADY_TIME)
    timers=[n.create_timer(.005,timer,clock=steady),n.create_timer(.2,report,clock=steady)]
    try: rclpy.spin(n)
    finally: n.destroy_node();rclpy.shutdown()

if __name__=="__main__": main()
