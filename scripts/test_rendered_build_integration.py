#!/usr/bin/env python3
"""Rendered-depth ROS build regression. No live camera, motor or field configuration.
The detector's poses/semantic labels and controller responses are synthetic fixtures.
The clearance, placement, verification gate, reference journal and material adapter are real nodes.
"""
import math
import os
import signal
import subprocess
import tempfile
import time
import uuid
from pathlib import Path

os.environ["ROS_LOCALHOST_ONLY"] = "1"
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from nvwa_interfaces.msg import (
    LocalizationHealth, MainTaskStatus, MainTaskFeedback, MaterialStageStatus,
    MaterialStageFeedback, MaterialPlacementEvidence, TowerLayerEvidenceArray,
    TowerLayerMeasurement, TowerClearanceEvidence, TowerVerificationEvidence,
    TowerBuildTarget, TowerBuildCompletion, TowerState, TowerEvent, EightTowerWorld,
    TopFlipPlan, TopFlipCandidate, FlipStageStatus, FlipStageFeedback, CuboidPose,
)

W, H, F = 320, 240, 300.
CX, CY = 159.5, 119.5
xx, yy = np.meshgrid(np.arange(W), np.arange(H))
RAYS = np.stack(((xx-CX)/F, (yy-CY)/F, np.ones_like(xx)), axis=-1)
BASE = (np.array([-.175, -.175, 0.]), np.array([.175, .175, .35]))
TOP = (np.array([-.1, -.1, .35]), np.array([.1, .1, .55]))
EXTRA = (np.array([.22, -.05, .1]), np.array([.29, .05, .22]))
ANGLES = [0., math.pi/4, math.pi/2, 3*math.pi/4]
# A deliberately complementary simulated pair; not measured BR mounting angles.
PAIR = (0, 3)
NAMES = ["block350_red", "top200"]
TOPICS = (
    "/tf", "/tf_static", "/br/camera/color/camera_info", "/br/camera/aligned_depth",
    "/br/localization/health", "/br/diagnostics/main_task_status", "/br/diagnostics/main_task_feedback",
    "/br/diagnostics/material_stage", "/br/diagnostics/material_stage_feedback",
    "/br/diagnostics/material_placement_evidence", "/br/diagnostics/material_plan",
    "/br/diagnostics/material_target_alignment", "/br/diagnostics/material_checkpoint",
    "/br/diagnostics/recovery_prefix", "/br/mission/fault",
    "/br/vision/partial_tower_candidates", "/br/vision/tower_layer_candidates",
    "/br/vision/tower_clearance_evidence", "/br/vision/full_tower_layers",
    "/br/world/tower_verification_evidence", "/br/mission/build_target",
    "/br/controller/build_completion", "/br/tower/finished_reference", "/br/tower/reference_builder_status",
    "/br/tower/observed", "/br/tower/rejected_observation", "/br/tower/events", "/br/world/eight_towers",
    "/br/mission/directives", "/br/mission/ack", "/br/vision/top_flip_candidates",
    "/br/diagnostics/flip_stage", "/br/diagnostics/flip_stage_feedback",
    "/br/vision/cuboid_poses",
)

def view(index):
    a = ANGLES[index]
    forward = np.array([-math.cos(a), -math.sin(a), 0.])
    right = np.cross(forward, [0., 0., 1.])
    down = np.cross(forward, right)
    return np.stack([right, down, forward]), np.array([1.2*math.cos(a), 1.2*math.sin(a), .35])

def render(index, boxes):
    rotation, origin = view(index)
    rays = RAYS @ rotation
    depth = np.full((H, W), 3.)
    # World-axis slab intersection, with a far optical-Z background.
    for lo, hi in boxes:
        with np.errstate(divide="ignore", invalid="ignore"):
            a, b = (lo-origin)/rays, (hi-origin)/rays
        near = np.maximum(np.minimum(a, b).max(axis=-1), 0.)
        far = np.minimum(np.maximum(a, b).min(axis=-1), 3.)
        depth = np.minimum(depth, np.where((near > 0) & (far >= near), near, 3.))
    return np.ascontiguousarray(depth, dtype="<f4")

def run(directory, transfer_only=False):
    token = uuid.uuid4().hex
    prefix = "/nvwa_rendered_" + token
    mapped = {x: prefix+x for x in TOPICS}
    frames = [token+"_optical_"+str(i) for i in range(4)]
    rclpy.init()
    node = rclpy.create_node("rendered_test_"+token)
    children = []
    stages, terminals, placements, reports, refs, statuses, verification = [], [], [], [], [], [], []
    observed, events, worlds, flips = [], [], [], []
    subscriptions = []
    publishers = []
    next_health = 0.

    def pub(cls, name, qos=10, discover=True):
        p = node.create_publisher(cls, mapped[name], qos)
        if discover:
            publishers.append(p)
        return p

    def sub(cls, name, callback):
        subscriptions.append(node.create_subscription(cls, mapped[name], callback, 10))
        return mapped[name]

    def stamp(msg, frame="map", t=None):
        msg.header.frame_id = frame
        msg.header.stamp = t if t is not None else node.get_clock().now().to_msg()

    def send(p, m):
        stamp(m)
        p.publish(m)

    def pump(seconds):
        nonlocal next_health
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            for p in children:
                if p.poll() is not None:
                    raise RuntimeError("Node exited: "+str(p.args))
            if time.monotonic()>=next_health:
                health = LocalizationHealth()
                health.odom_valid = health.global_pose_valid = True
                health.position_std_m = health.yaw_std_rad = .01
                send(health_pub, health)
                next_health = time.monotonic()+.06
            rclpy.spin_once(node, timeout_sec=.005)

    def wait(fn, reason, timeout=4.):
        end = time.monotonic()+timeout
        while time.monotonic()<end:
            x = fn()
            if x:
                return x
            pump(.01)
        raise RuntimeError(reason+"; stages="+str([(s.object_index,s.stage,s.reason) for s in stages[-6:]])+
                           "; clearance="+str([(r.reason,r.free_samples,r.unknown_samples) for r in reports[-6:]]))

    def launch(pkg, exe, params):
        command = ["ros2","run",pkg,exe,"--ros-args","-r","__node:="+exe+"_"+token]
        for x in params:
            command += ["-p",x]
        for a,b in mapped.items():
            command += ["-r",a+":="+b]
        children.append(subprocess.Popen(command,start_new_session=True))

    health_pub = pub(LocalizationHealth,"/br/localization/health")
    selection_pub = pub(MainTaskStatus,"/br/diagnostics/main_task_status")
    feedback_pub = pub(MaterialStageFeedback,"/br/diagnostics/material_stage_feedback")
    info_pub = pub(CameraInfo,"/br/camera/color/camera_info",qos_profile_sensor_data)
    depth_pub = pub(Image,"/br/camera/aligned_depth",qos_profile_sensor_data)
    partial_pub = pub(TowerLayerEvidenceArray,"/br/vision/partial_tower_candidates")
    full_pub = pub(TowerLayerEvidenceArray,"/br/vision/tower_layer_candidates")
    target_pub = pub(TowerBuildTarget,"/br/mission/build_target")
    completion_pub = pub(TowerBuildCompletion,"/br/controller/build_completion")
    flip_plan_pub = pub(TopFlipPlan,"/br/vision/top_flip_candidates")
    flip_feedback_pub = pub(FlipStageFeedback,"/br/diagnostics/flip_stage_feedback")
    cuboid_pub = pub(CuboidPose,"/br/vision/cuboid_poses",discover=transfer_only)
    tf_pub = pub(TFMessage,"/tf_static",QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    watched = [
        sub(MaterialStageStatus,"/br/diagnostics/material_stage",stages.append),
        sub(MainTaskFeedback,"/br/diagnostics/main_task_feedback",terminals.append),
        sub(MaterialPlacementEvidence,"/br/diagnostics/material_placement_evidence",placements.append),
        sub(TowerClearanceEvidence,"/br/vision/tower_clearance_evidence",reports.append),
        sub(TowerState,"/br/tower/finished_reference",refs.append),
        sub(String,"/br/tower/reference_builder_status",lambda x: statuses.append(x.data)),
        sub(TowerVerificationEvidence,"/br/world/tower_verification_evidence",verification.append),
        sub(TowerState,"/br/tower/observed",observed.append),
        sub(TowerEvent,"/br/tower/events",events.append),
        sub(EightTowerWorld,"/br/world/eight_towers",worlds.append),
        sub(FlipStageStatus,"/br/diagnostics/flip_stage",flips.append),
    ]
    # Test-only site coordinates and rule, never installed or used as field defaults.
    regions = Path(directory)/"synthetic_regions.yaml"
    regions.write_text("frame_id: map\nmeasured_config: true\ntask_scope_reviewed: true\nsites:\n"+
        "".join(f"  - id: {i}\n    min_xyz_m: [{3*(i-1)-.30}, -.30, 0.]\n"
                f"    max_xyz_m: [{3*(i-1)+.30}, .30, .60]\n    site_origin_xyz_m: [{3*(i-1)}, 0., 0.]\n"
                "    association_radius_m: .40\n    placement_xy_tolerance_m: .03\n" for i in range(1,9)))
    transfer_regions = Path(directory)/"synthetic_transfer.yaml"
    transfer_regions.write_text("frame_id: map\nmeasured_config: true\ntask_scope_reviewed: true\n"
                                "targets:\n  - id: 9\n    min_xyz_m: [-.30, -.30, 0.]\n    max_xyz_m: [.30, .30, .60]\n")
    rules = Path(directory)/"synthetic_rules.yaml"
    rules.write_text("approved: true\nsource_document: SYNTHETIC_TEST_ONLY\nsource_revision: fixture-v1\n"
                     "rules:\n  - id: fixture-rule\n    layers_bottom_to_top: [block350_red, top200]\n"
                     "    allowed_top_directions: [RED_UP]\n")
    journal = Path(directory)/"synthetic_reference.txt"
    identity = "goal:rendered-build"
    source_ids = ["fixture-base","fixture-top"]
    images = {(n,i,extra):render(i,([BASE] if n==1 else [BASE,TOP])+([EXTRA] if extra else []))
              for n in (1,2) for i in range(4) for extra in (False,True)}

    def stage(index, name):
        s = wait(lambda: next((x for x in stages if x.mission_sequence==1 and
                               x.object_index==index and x.stage==name),None),"Missing stage "+name)
        assert s.diagnostic_only and not s.execution_authorized
        return s

    def acknowledge(index):
        for name,held in (("ACQUIRE",False),("ALIGN",False),("GRASP",True),("CARRY",True),("PLACE",True),("RELEASE",False)):
            s = stage(index,name)
            assert s.source_item_id==source_ids[index]
            pump(.025)
            f = MaterialStageFeedback()
            f.mission_sequence,f.operation_id,f.stage_sequence = 1,identity,s.stage_sequence
            f.stage,f.object,f.source_item_id = s.stage,s.object,s.source_item_id
            f.healthy=f.completed=f.confirmed=f.actuator_stopped=f.possession_known=f.target_bound=True
            f.holding=held
            f.evidence_header.frame_id="map"
            f.evidence_header.stamp=node.get_clock().now().to_msg()
            send(feedback_pub,f)
        s=stage(index,"VERIFY")
        pump(.025)
        return s

    def frame(n,index,*,extra=False,missing=False,wrong_color=False,exact=True):
        # Each acquisition uses one static calibrated camera, camera info and exact optical Z.
        t=node.get_clock().now().to_msg()
        info=CameraInfo()
        stamp(info,frames[index],t)
        info.width,info.height=W,H
        info.k=[F,0.,CX,0.,F,CY,0.,0.,1.]
        info.d=[0.]*5
        info.distortion_model="plumb_bob"
        info_pub.publish(info)
        pump(.012)
        depth=Image()
        stamp(depth,frames[index],t)
        depth.width,depth.height,depth.encoding,depth.step=W,H,"32FC1",4*W
        depth.data=(np.zeros((H,W),dtype="<f4") if missing else images[n,index,extra]).tobytes()
        if exact:
            depth_pub.publish(depth)
        pump(.018)
        # A different camera's calibration may arrive before this detector result.
        # Its frame must not overwrite the current candidate's calibration/depth.
        other=CameraInfo()
        stamp(other,frames[3 if index==0 else 0],t)
        other.width,other.height=W,H
        other.k=[F,0.,CX,0.,F,CY,0.,0.,1.]
        other.d=[0.]*5;other.distortion_model="plumb_bob"
        info_pub.publish(other);pump(.005)
        m=TowerLayerEvidenceArray()
        stamp(m,"map",t)
        m.first_evidence_header=m.header
        m.site_id=m.tower_id=1
        m.known_site=m.camera_to_map_tf_verified=True
        m.source_camera_frame=frames[index]
        m.evidence_origin="partial_assembly_candidate" if n==1 else "pose_assembly_candidate"
        m.tower_pose_map.pose.orientation.w=1.
        m.expected_layers_bottom_to_top=NAMES[:n]
        if n==2:
            m.semantic_up_color=m.upward_top_color="BLUE_UP" if wrong_color else "RED_UP"
            m.semantic_color_source="INFERRED_FROM_VISIBLE_FACE"
            m.red_axis_map.z=-1. if wrong_color else 1.
        else:
            m.semantic_up_color=m.upward_top_color="UNKNOWN"
        for i in range(n):
            l=TowerLayerMeasurement()
            l.class_name=NAMES[i]
            l.object_pose_map.position.z=0. if i==0 else .35
            l.object_pose_map.orientation.w=1.
            l.confidence=.99
            l.reprojection_rmse_px=1.
            # Simulated upstream detection claims; the node independently intersects
            # these claimed masks with the rendered actual depth measurements.
            l.depth_surface_evaluated=l.depth_surface_supported=True
            l.depth_expected_samples=100
            l.depth_surface_coverage=1.
            l.depth_face_supported_mask=15
            l.depth_face_expected_samples=[100]*4+[0]*2
            l.depth_face_coverage=[1.]*4+[0.]*2
            m.measured_layers_bottom_to_top.append(l)
        before=len(reports)
        (partial_pub if n==1 else full_pub).publish(m)
        result=wait(lambda: next((x for x in reports[before:] if x.header.stamp==t),None),
                    "No depth clearance result")
        return t,result

    def placement_at(t):
        return wait(lambda: next((x for x in placements if x.header.stamp==t),None),"No placement result")

    def verify_stage(n,s):
        # Incomplete coverage, missing exact frame, zero returns and a real obstacle
        # must not advance the adapter, even though upstream reports supported faces.
        for _ in range(3):
            t,r=frame(n,0)
            assert r.unknown_samples>0 and not placement_at(t).independently_verified
        t,r=frame(n,1,exact=False)
        assert r.reason=="NO_EXACT_DEPTH" and not placement_at(t).independently_verified
        t,r=frame(n,0,missing=True)
        assert not placement_at(t).independently_verified
        t,r=frame(n,0,extra=True)
        assert not placement_at(t).independently_verified
        if n==2:
            t,r=frame(n,0,wrong_color=True)
            assert not placement_at(t).independently_verified
        assert not any(x.stage_sequence>s.stage_sequence for x in stages)
        pump(.55)  # expiry of incomplete/conflicted view window; no new evidence
        # Complete six or more acquisitions within repeated bounded windows.
        # Wait for actual state progression instead of publishing a success message.
        for i in range(24):
            t,r=frame(n,PAIR[i%2])
            pump(.005)
            if any(x.stage_sequence>s.stage_sequence or x.stage=="WAIT_COMMITTED_REFERENCE" for x in stages):
                break
        if n==1:
            stage(1,"ACQUIRE")
        else:
            stage(1,"WAIT_COMMITTED_REFERENCE")
        positives=[x for x in placements if x.stage_sequence==s.stage_sequence and x.independently_verified]
        assert len(positives)>=3
        assert all(x.source_item_id==s.source_item_id and x.destination_verified for x in positives)
        print("PASS: rendered depth drove layer",n,"using",len(positives),"positive placement reports",flush=True)

    try:
        launch("nvwa_br_mission","br_material_task_adapter",["enable_shadow:=true","automatic_material_plan:=true"])
        launch("nvwa_br_evidence","br_tower_clearance",["enable_placement_evidence:=true",
               "enable_task_certification:=true","regions_yaml:="+str(regions)]+
               (["transfer_regions_yaml:="+str(transfer_regions)] if transfer_only else []))
        launch("nvwa_br_evidence","br_evidence_gate",[])
        launch("nvwa_br_world","br_finished_reference_builder",["enable_reference_publication:=true",
               "rules_yaml:="+str(rules),"reference_store_path:="+str(journal)])
        launch("nvwa_br_verifier","br_tower_verifier",["rules_yaml:="+str(rules)])
        launch("nvwa_br_monitor","tower_monitor",[])
        launch("nvwa_br_world_state","br_world_state",["publish_interval_ms:=40"])
        launch("nvwa_br_top_face","br_flip_shadow",["enable_shadow:=true","bind_main_task:=true","stage_timeout_s:=15.0"])
        wait(lambda: all(p.get_subscription_count()>0 for p in publishers) and
             all(node.count_publishers(x)>0 for x in watched),"DDS discovery",25.)
        tf=TFMessage()
        for i,a in enumerate(ANGLES):
            _,origin=view(i)
            t=TransformStamped()
            stamp(t)
            t.child_frame_id=frames[i]
            t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,origin)
            c,s=math.cos(a/2),math.sin(a/2)
            t.transform.rotation.x=(-c+s)/2
            t.transform.rotation.y=(-c-s)/2
            t.transform.rotation.z=(c+s)/2
            t.transform.rotation.w=(c-s)/2
            tf.transforms.append(t)
        tf_pub.publish(tf)
        pump(.15)
        if transfer_only:
            identity="goal:fixture-transfer"
            m=MainTaskStatus()
            m.sequence,m.world_revision,m.target_id=1,1,9
            m.task,m.phase,m.identity="TRANSFER","SELECTED",identity
            m.goal_id="fixture-transfer";m.objects=["block350_red"];m.source_item_ids=["fixture-transfer-base"]
            m.automatic_plan=m.diagnostic_only=True
            send(selection_pub,m)
            for name,held in (("ACQUIRE",False),("ALIGN",False),("GRASP",True),("CARRY",True),
                              ("PLACE",True),("RELEASE",False)):
                s=stage(0,name);pump(.025)
                f=MaterialStageFeedback()
                f.mission_sequence,f.operation_id,f.stage_sequence=1,identity,s.stage_sequence
                f.stage,f.object,f.source_item_id=s.stage,s.object,s.source_item_id
                f.healthy=f.completed=f.confirmed=f.actuator_stopped=f.possession_known=f.target_bound=True
                f.holding=held;stamp(f);f.evidence_header=f.header
                feedback_pub.publish(f)
            verify=stage(0,"VERIFY");pump(.025)
            def transfer_frame(index, *, bad=None):
                a=ANGLES[index];rotation,origin=view(index)
                t=node.get_clock().now().to_msg()
                info=CameraInfo();stamp(info,frames[index],t);info.width,info.height=W,H
                info.k=[F,0.,CX,0.,F,CY,0.,0.,1.];info.d=[0.]*5;info.distortion_model="plumb_bob"
                info_pub.publish(info);pump(.012)
                depth=Image();stamp(depth,frames[index],t)
                depth.width,depth.height,depth.step,depth.encoding=W,H,4*W,"32FC1"
                offset=np.array([.2,0.,0.]) if bad=="outside" else np.zeros(3)
                boxes=[(BASE[0]+offset,BASE[1]+offset)]
                if bad=="obstacle":boxes.append(EXTRA)
                depth.data=(np.zeros((H,W),dtype="<f4") if bad=="zero" else render(index,boxes)).tobytes()
                if bad!="missing":depth_pub.publish(depth)
                pump(.018)
                msg=CuboidPose();stamp(msg,frames[index],t)
                msg.pose_valid=True;msg.class_id=1 if bad=="class" else 0
                msg.frame_detection_count=2 if bad=="ambiguous" else 1
                msg.detection_confidence=.99;msg.reprojection_rmse_px=1.
                p=rotation@(offset-origin)
                msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=map(float,p)
                c,s=math.cos(a/2),math.sin(a/2)
                # Inverse of map<-optical static rotation (camera<-map).
                q=msg.pose.pose.orientation
                q.x,q.y,q.z,q.w=(c-s)/2,(c+s)/2,-(c+s)/2,(c-s)/2
                before=len(placements);cuboid_pub.publish(msg)
                result=wait(lambda:next((x for x in placements[before:] if x.header.stamp==t),None),
                            "No transfer placement evidence")
                return result
            for _ in range(3):assert not transfer_frame(0).independently_verified
            for bad in ("class","ambiguous","outside","missing","zero"):
                assert not transfer_frame(0,bad=bad).independently_verified
            for i in range(8):assert not transfer_frame(PAIR[i%2],bad="obstacle").independently_verified
            assert not any(x.completed for x in terminals)
            pump(.55)
            # MaterialSequence enters DONE on the third consecutive verified
            # placement. Clearance then stops replying to new cuboids, even
            # if this subscriber has not received the terminal callback yet.
            streak=0
            for i in range(32):
                out=transfer_frame(PAIR[i%2])
                assert out.operation_id==identity and out.stage_sequence==verify.stage_sequence
                assert out.mission_sequence==1 and out.target_id==9
                streak=streak+1 if out.independently_verified and out.destination_verified else 0
                if streak==3:break
                assert not any(x.completed for x in terminals)
                pump(.005)
            assert streak==3, "Expected three consecutive verified transfer placements"
            done=wait(lambda:next((x for x in terminals if x.completed),None),"No transfer terminal")
            assert done.task=="TRANSFER" and done.hardware_confirmed and done.vision_confirmed and done.empty_tool_confirmed
            assert done.target_id==9 and done.identity==identity
            positives=[x for x in placements if x.independently_verified]
            assert len(positives)>=3 and all(x.source_item_id=="fixture-transfer-base" and x.destination_verified for x in positives)
            print("PASS: transfer real depth -> bounded region -> material adapter terminal",flush=True)
            return
        target=TowerBuildTarget()
        target.mission_sequence,target.site_id,target.operation_id=1,1,identity
        target.rule_id,target.target_up_color= "fixture-rule","RED_UP"
        target.target_layers_bottom_to_top=NAMES
        send(target_pub,target)
        wait(lambda: "WAITING_REAL_BUILD_COMPLETION" in statuses,"Reference target not accepted")
        m=MainTaskStatus()
        m.sequence,m.world_revision,m.target_id=1,1,1
        m.task,m.phase,m.identity="BUILD_TOWER","SELECTED",identity
        m.goal_id,m.rule_id,m.target_up_color="rendered-build","fixture-rule","RED_UP"
        m.objects,m.source_item_ids=NAMES,source_ids
        m.automatic_plan=m.diagnostic_only=True
        send(selection_pub,m)
        verify_stage(1,acknowledge(0))
        verify_stage(2,acknowledge(1))
        assert not refs and not any(x.completed for x in terminals)
        # Synthetic explicit physical completion, intentionally AFTER all layers.
        # Reset pre-completion visual accumulator with a missing-depth acquisition.
        completion=TowerBuildCompletion()
        completion.mission_sequence,completion.site_id,completion.operation_id=1,1,identity
        completion.controller_healthy=completion.command_received=completion.operation_completed=True
        completion.physical_result_verified=completion.actuator_stopped=True
        send(completion_pub,completion)
        wait(lambda: "WAITING_POST_ACTION_VISION" in statuses,"Build completion not accepted")
        frame(2,0,missing=True)
        for i in range(24):
            frame(2,PAIR[i%2])
            pump(.01)
            if any(x.completed for x in terminals):
                break
        ref=wait(lambda: next(iter(refs),None),"No committed reference")
        terminal=wait(lambda: next((x for x in terminals if x.completed),None),"No terminal build completion")
        assert ref.verified and ref.build_mission_sequence==1 and ref.build_operation_id==identity
        assert list(ref.layers_bottom_to_top)==NAMES and ref.top_orientation=="RED_UP"
        assert journal.is_file() and journal.stat().st_size>0
        assert terminal.hardware_confirmed and terminal.vision_confirmed and terminal.empty_tool_confirmed
        assert any(x.evidence_source=="task_exterior_v2" for x in verification)
        print("PASS: rendered RGB-D -> clearance -> evidence gate -> journal -> terminal",flush=True)

        # Re-use the actual committed build reference. No direct TowerState,
        # TowerEvent, EightTowerWorld or terminal feedback publisher in this test.
        # The opposing BLUE_UP tower has identical cube geometry; only the
        # synthetic upstream color-axis label differs from the reference.
        frame(2,0,missing=True)
        def changed_world():
            if not worlds:return None
            w=worlds[-1]
            age=node.get_clock().now().nanoseconds-(w.observed[0].header.stamp.sec*10**9+
                                                    w.observed[0].header.stamp.nanosec)
            if w.reference_exists[0] and w.observed_fresh[0] and w.unresolved_change[0] and \
               w.repair_suggestion[0]=="FLIP_180_CANDIDATE" and 0<=age<250000000:
                return w
        for i in range(40):
            frame(2,PAIR[i%2],wrong_color=True)
            pump(.01)
            if changed_world():break
        w=wait(changed_world,"No genuine changed world")
        change=next(x for x in events if x.event_type=="TOP_FLIPPED")
        assert change.reference_version==ref.state_version and change.tower_id==1
        assert w.change_event_version[0]==change.current_version
        m=MainTaskStatus()
        m.sequence,m.world_revision,m.target_id=2,w.world_revision,1
        m.task,m.phase="REPAIR_TOWER","SELECTED"
        m.reference_version,m.change_event_version=ref.state_version,change.current_version
        m.repair_action,m.target_up_color="FLIP_180_CANDIDATE","RED_UP"
        m.identity=f"repair:1:{m.reference_version}:{m.change_event_version}:{m.repair_action}"
        m.automatic_plan=m.diagnostic_only=True
        send(selection_pub,m)
        pump(.04)
        plan=TopFlipPlan()
        plan.mission_sequence,plan.reference_version,plan.tower_id=2,ref.state_version,1
        plan.operation_id,plan.target_up_color=m.identity,"RED_UP"
        plan.current_up_color="BLUE_UP";plan.geometry_valid=True
        plan.current_object_pose_map.orientation.w=1.
        c=TopFlipCandidate();c.angle_rad=math.pi;c.axis_map.x=1.
        # A half turn about +X has w=0. The ROS identity default has w=1.
        q=c.target_object_pose_map.orientation
        q.x,q.y,q.z,q.w=1.,0.,0.,0.
        c.static_grasp_screen_passed=True;plan.candidates=[c]
        send(flip_plan_pub,plan)
        def flip_stage(phase):
            s=wait(lambda:next((x for x in flips if x.mission_sequence==2 and x.phase==phase),None),
                   "Missing flip "+phase)
            assert s.diagnostic_only
            return s
        for phase,held in (("ALIGN",False),("GRASP",True),("LIFT",True),
                           ("ROTATE",True),("PLACE",True),("RELEASE",False)):
            s=flip_stage(phase);pump(.025)
            f=FlipStageFeedback()
            f.mission_sequence,f.reference_version,f.tower_id=s.mission_sequence,s.reference_version,s.tower_id
            f.operation_id,f.target_up_color,f.stage_sequence,f.phase=s.operation_id,s.target_up_color,s.stage_sequence,s.phase
            f.healthy=f.completed=f.confirmed=f.actuator_stopped=f.possession_known=True
            f.holding=held
            send(flip_feedback_pub,f)
        verify=flip_stage("VERIFY")
        pump(.03)
        # Post-release wrong color, no exact depth, zero depth and extra object
        # are not allowed to produce a completed repair.
        for i in range(8):frame(2,PAIR[i%2],wrong_color=True)
        frame(2,0,exact=False)
        frame(2,0,missing=True)
        for i in range(8):frame(2,PAIR[i%2],extra=True)
        assert not any(x.sequence==2 and x.completed for x in terminals)
        assert not any(x.event_type=="TOWER_RECOVERED" for x in events)
        # Force an independent post-release window before the restored geometry.
        frame(2,0,missing=True)
        for i in range(40):
            frame(2,PAIR[i%2])
            pump(.01)
            if any(x.sequence==2 and x.completed for x in terminals) and \
               any(x.event_type=="TOWER_RECOVERED" for x in events):break
        repaired=wait(lambda:next((x for x in terminals if x.sequence==2 and x.completed),None),
                      "No real post-release repair terminal")
        recovered=wait(lambda:next((x for x in events if x.event_type=="TOWER_RECOVERED"),None),
                       "No recovered event")
        assert repaired.hardware_confirmed and repaired.vision_confirmed and repaired.empty_tool_confirmed
        def ns(h):return h.stamp.sec*10**9+h.stamp.nanosec
        assert ns(repaired.first_evidence_header)>ns(verify.header)
        assert recovered.reference_version==ref.state_version
        wait(lambda:worlds and worlds[-1].reference_exists[0] and not worlds[-1].unresolved_change[0] and
             worlds[-1].change_event_version[0]==recovered.current_version,"World not recovered")
        print("PASS: actual reference -> altered RGB-D -> event/world -> repair -> restored RGB-D -> recovered",flush=True)
    finally:
        for p in children:
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGTERM)
        for p in children:
            try:
                p.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGKILL)
                p.wait()
        node.destroy_node()
        rclpy.shutdown()

if __name__=="__main__":
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("--transfer",action="store_true")
    args=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="nvwa_rendered_fixture_") as path:
        run(path,transfer_only=args.transfer)
