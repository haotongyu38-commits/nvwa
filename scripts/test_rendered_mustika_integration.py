#!/usr/bin/env python3
"""B21: synthetic detection + rendered sphere -> real pose -> real shadow.
No production topics, actuator, trained detector or real field data."""
import os
import signal
import subprocess
import time
import uuid
os.environ["ROS_LOCALHOST_ONLY"] = "1"
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from nvwa_interfaces.msg import (
    MainTaskStatus, MainTaskFeedback, LocalizationHealth, MustikaDetection,
    MustikaPose, MustikaStageFeedback, MustikaStageStatus, MustikaPlacementEvidence,
)
W,H,F,CX,CY,R=320,240,450.,160.,120.,.105
xx,yy=np.meshgrid(np.arange(W),np.arange(H))
ray=np.stack(((xx-CX)/F,(yy-CY)/F,np.ones_like(xx)),axis=-1)
a=(ray*ray).sum(axis=-1)
def render(z):
    b=z*ray[...,2]
    disc=b*b-a*(z*z-R*R)
    return np.ascontiguousarray(np.where(disc>=0,(b-np.sqrt(np.maximum(disc,0)))/a,2.),dtype="<f4")
def run():
    token=uuid.uuid4().hex
    frame="mustika_"+token
    topics={
        "selection":(MainTaskStatus,"/br/diagnostics/main_task_status"),
        "health":(LocalizationHealth,"/br/localization/health"),
        "feedback":(MustikaStageFeedback,"/br/diagnostics/mustika_stage_feedback"),
        "stage":(MustikaStageStatus,"/br/diagnostics/mustika_stage"),
        "terminal":(MainTaskFeedback,"/br/diagnostics/main_task_feedback"),
        "placement":(MustikaPlacementEvidence,"/br/diagnostics/mustika_placement_evidence"),
        "pose":(MustikaPose,"/br/vision/mustika_pose"),
        "detection":(MustikaDetection,"/br/vision/mustika_detection"),
        "info":(CameraInfo,"/br/camera/color/camera_info"),
        "depth":(Image,"/br/camera/aligned_depth"),
        "tf":(TFMessage,"/tf_static"),
    }
    names={k:"/nvwa_mustika_"+token+v[1] for k,v in topics.items()}
    rclpy.init()
    node=rclpy.create_node("mustika_fixture_"+token)
    children=[]
    events={k:[] for k in ("stage","terminal","placement","pose")}
    pubs={}
    subs=[]
    next_health=0.
    for k,(cls,_) in topics.items():
        if k in events:
            subs.append(node.create_subscription(cls,names[k],events[k].append,10))
        else:
            qos=(qos_profile_sensor_data if k in ("info","depth","detection") else
                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL) if k=="tf" else 10)
            pubs[k]=node.create_publisher(cls,names[k],qos)
    def stamp(m,f="map",t=None):
        m.header.frame_id=f
        m.header.stamp=t if t is not None else node.get_clock().now().to_msg()
    def send(k,m):
        stamp(m);pubs[k].publish(m)
    def pump(seconds):
        nonlocal next_health
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if any(p.poll() is not None for p in children):
                raise RuntimeError("Fixture child exited")
            if time.monotonic()>=next_health:
                h=LocalizationHealth()
                h.odom_valid=h.global_pose_valid=True
                h.position_std_m=h.yaw_std_rad=.01
                send("health",h);next_health=time.monotonic()+.06
            rclpy.spin_once(node,timeout_sec=.005)
    def wait(fn,why,timeout=3.):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            x=fn()
            if x:return x
            pump(.01)
        raise RuntimeError(why+"; pose="+str([(x.valid,x.reason) for x in events["pose"][-4:]])+
                           "; stages="+str([x.stage for x in events["stage"][-4:]]))
    def launch(pkg,exe,params):
        args=["ros2","run",pkg,exe,"--ros-args","-r","__node:="+exe+"_"+token]
        for k,(_,src) in topics.items():args+=["-r",src+":="+names[k]]
        args+=["-r","/tf:=/nvwa_mustika_"+token+"/tf","-r","/br/mission/fault:=/nvwa_mustika_"+token+"/fault"]
        for p in params:args+=["-p",p]
        children.append(subprocess.Popen(args,start_new_session=True))
    def scene(z=1.,bad=None):
        t=node.get_clock().now().to_msg()
        i=CameraInfo();stamp(i,frame,t);i.width,i.height=W,H
        i.k=[F,0.,CX,0.,F,CY,0.,0.,1.];i.d=[0.]*5;i.distortion_model="plumb_bob"
        pubs["info"].publish(i);pump(.02)
        d=Image();stamp(d,frame,t);d.width,d.height,d.step,d.encoding=W,H,4*W,"32FC1"
        img=render(z)
        if bad=="zero":img[:]=0.
        if bad=="occlusion":img[72:120,112:160]=.5
        d.data=img.tobytes()
        if bad!="missing":pubs["depth"].publish(d)
        pump(.025)
        # Interleave another camera's different intrinsics before the first camera's detection.
        other=CameraInfo();stamp(other,frame+"_other",t);other.width,other.height=W,H
        other.k=[F+30.,0.,CX,0.,F+30.,CY,0.,0.,1.];other.d=[0.]*5
        other.distortion_model="plumb_bob"
        pubs["info"].publish(other);pump(.005)
        m=MustikaDetection();stamp(m,frame,t);m.image_width,m.image_height=W,H
        half=F*R/np.sqrt(z*z-R*R)
        m.x1,m.y1,m.x2,m.y2=map(float,(CX-half,CY-half,CX+half,CY+half))
        m.valid=True;m.confidence=.99
        pubs["detection"].publish(m)
        p=wait(lambda:next((x for x in events["placement"] if x.header.stamp==t),None),"missing placement")
        q=wait(lambda:next((x for x in events["pose"] if x.header.stamp==t),None),"missing pose")
        return p,q
    try:
        launch("nvwa_br_pose_fusion","br_mustika_pose",["measured_radius_m:=0.105","max_depth_skew_s:=0.0","enable_placement_evidence:=true"])
        launch("nvwa_br_mission","br_mustika_shadow",["enable_shadow:=true","bind_main_task:=true","automatic_material_plan:=true","stage_timeout_s:=15.0"])
        wait(lambda:all(p.get_subscription_count()>0 for p in pubs.values()) and
             all(node.count_publishers(names[k])>0 for k in events),"DDS discovery",25.)
        t=TransformStamped();stamp(t);t.child_frame_id=frame;t.transform.rotation.w=1.
        pubs["tf"].publish(TFMessage(transforms=[t]));pump(.2)
        m=MainTaskStatus()
        m.sequence,m.world_revision,m.target_id=1,1,9
        m.task,m.phase,m.identity="COLLECT_MUSTIKA","SELECTED","goal:fixture"
        m.goal_id="fixture";m.objects=["mustika"];m.source_item_ids=["fixture-ball"]
        m.destination_id="fixture-bin";m.radius_m=R;m.measured_destination=True
        m.destination_min.x=m.destination_min.y=-.2;m.destination_min.z=.8
        m.destination_max.x=m.destination_max.y=.2;m.destination_max.z=1.2
        m.automatic_plan=m.diagnostic_only=True
        send("selection",m)
        for name,held in (("APPROACH",False),("ALIGN",False),("GRASP",True),("LIFT",True),
                          ("TRANSPORT",True),("PLACE",True),("RELEASE",False)):
            s=wait(lambda:next((x for x in events["stage"] if x.stage==name),None),name)
            assert s.diagnostic_only and not s.execution_authorized
            pump(.03)
            f=MustikaStageFeedback()
            f.mission_sequence,f.operation_id,f.stage_sequence,f.stage=s.mission_sequence,s.operation_id,s.stage_sequence,s.stage
            f.source_item_id=s.source_item_id
            f.healthy=f.completed=f.confirmed=f.actuator_stopped=f.possession_known=True
            f.holding=held
            send("feedback",f)
        verify=wait(lambda:next((x for x in events["stage"] if x.stage=="VERIFY"),None),"VERIFY")
        pump(.04)
        for bad in ("missing","zero","occlusion"):
            p,q=scene(bad=bad)
            assert not p.independently_verified and not q.valid
        p,q=scene(z=1.45)
        assert q.valid and not p.independently_verified
        assert not any(x.completed for x in events["terminal"])
        for _ in range(2):
            p,q=scene();assert q.valid and p.independently_verified
        p,q=scene(bad="zero");assert not p.independently_verified
        assert not any(x.completed for x in events["terminal"])
        for _ in range(3):
            p,q=scene();assert q.valid and p.independently_verified
            assert p.source_item_id=="fixture-ball" and p.header.frame_id=="map"
            assert abs(p.center_map.z-1.)<.003
        done=wait(lambda:next((x for x in events["terminal"] if x.completed),None),"terminal")
        assert done.hardware_confirmed and done.vision_confirmed and done.empty_tool_confirmed
        assert done.first_evidence_header.stamp.sec*10**9+done.first_evidence_header.stamp.nanosec > verify.header.stamp.sec*10**9+verify.header.stamp.nanosec
        print("PASS: real RGB-D fit, destination gate, invalid reset, three post-release observations",flush=True)
    finally:
        for p in children:
            if p.poll() is None:os.killpg(p.pid,signal.SIGTERM)
        for p in children:
            try:p.wait(timeout=4)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        node.destroy_node();rclpy.shutdown()
if __name__=="__main__":run()
