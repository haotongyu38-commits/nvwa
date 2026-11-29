#!/usr/bin/env python3
"""Single-camera B54 geometry lifecycle audit. No image subscriptions."""
import argparse
from collections import Counter
import math
import os
from pathlib import Path
import statistics
import time

def fields(status):
    return {v.key: v.value for v in status.values}

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--seconds", type=float, default=30.)
    p.add_argument("--expect-render", type=int, choices=(0,1), required=True)
    p.add_argument("--expect-track-reference", choices=("ODOM","OPTICAL_LOCAL"),
                   help="require the selected tracking reference for all sampled task frames")
    p.add_argument("--require-filter", action="store_true",
                   help="require at least one observed-only metric motion estimate")
    p.add_argument("--expect-flip-track", type=int,
                   help="require a selected local track without retargeting; at least one READY sample")
    a = p.parse_args()
    if a.expect_flip_track is not None and a.expect_flip_track<=0:
        p.error("expect-flip-track must be positive")
    if not math.isfinite(a.seconds) or not 5 <= a.seconds <= 120:
        p.error("seconds must be 5..120")
    import yaml
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1] /
                          "configs/bringup/b54_camera.yaml").read_text())
    os.environ["ROS_DOMAIN_ID"] = str(cfg["ros_domain_id"])
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    rclpy.init()
    node = rclpy.create_node("b54_geometry_audit_" + str(os.getpid()))
    stats, frames = [], []
    instance_reasons = Counter()
    near_top_samples = []
    joint_top_samples = []
    qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
    def on_stats(m):
        for s in m.status:
            if s.name == "br_tensorrt_box_pipeline":
                stats.append(fields(s))
    def on_task(m):
        if m.status and m.status[0].name == "b53/frame":
            d = fields(m.status[0])
            stamp = m.header.stamp.sec*10**9 + m.header.stamp.nanosec
            d["_age_ms"] = (node.get_clock().now().nanoseconds - stamp)/1e6
            frames.append(d)
            for status in m.status[1:]:
                if not status.name.startswith("b53/instance/"):
                    continue
                row = fields(status)
                for k in ("orientation_reason","color_source","fusion_reason","size_reject_reason","top_missing_evidence"):
                    instance_reasons[(k,row.get(k,"MISSING"))] += 1
                if row.get("joint_top_refined") == "true":
                    joint_top_samples.append(row)
                if row.get("near_top_refined") == "true":
                    near_top_samples.append(row)
                if row.get("class_id") == "-1":
                    instance_reasons[("unknown_orientation_reason",row.get("orientation_reason","NOT_RUN"))] += 1
    def numeric(rows,key):
        out=[]
        for row in rows:
            try:
                x=float(row[key])
                if math.isfinite(x): out.append(x)
            except (KeyError,ValueError,TypeError): pass
        return out
    def describe(rows,key):
        vals=sorted(numeric(rows,key))
        if not vals: return "--"
        return "%.2f / %.2f"%(statistics.median(vals),vals[math.ceil(len(vals)*.95)-1])
    try:
        node.create_subscription(DiagnosticArray,"/br/diagnostics/box_pipeline_stats",on_stats,qos)
        node.create_subscription(DiagnosticArray,"/br/diagnostics/b53_task_preview",on_task,qos)
        deadline=time.monotonic()+a.seconds
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
        print("[geometry] domain=%s stats=%s task samples=%s"%(cfg["ros_domain_id"],len(stats),len(frames)))
        for k in ("camera_input_fps","pose_completed_fps","seg_completed_fps","geometry_fps","render_fps","depth_preview_ms"):
            print("  %s p50/p95=%s"%(k,describe(stats,k)))
        for k in ("geometry_enqueued_total","geometry_completed_total","geometry_skipped_total",
                  "geometry_gate_skipped_total","geometry_expired_total","geometry_errors_total","geometry_calibration_changed_total"):
            vals=numeric(stats,k)
            print("  %s delta=%s"%(k,int(vals[-1]-vals[0]) if len(vals)>=2 else "--"))
        for k in ("rgbd_sync","rgbd_bind_phase","calibration_epoch","track_reference",
                  "track_reference_epoch","track_reference_reason","track_odom_tf_valid",
                  "flip_preview_track_id","flip_preview_state","flip_preview_action",
                  "flip_visible_up","flip_visible_action","flip_display_state","flip_display_action","flip_display_association",
                  "tower_pose_valid","tower_pose_source","tower_pose_pnp_method","tower_pose_pnp_reason","tower_pose_depth_planes","tower_pose_depth_planes_raw","tower_visible_anchor_valid","joint_top_enabled"):
            print("  %s=%s"%(k,dict(Counter(r.get(k,"MISSING") for r in frames))))
        for k in ("rgbd_depth_delta_ms","rgbd_info_delta_ms","_age_ms","geometry_candidates","geometry_attempted",
                  "geometry_measured","geometry_budget_skipped","geometry_expired_skipped","geometry_invalid_candidate",
                  "geometry_depth_insufficient","geometry_no_plane","geometry_merged_skipped","background_skipped","geometry_fair_max_debt","track_filtered_count","track_projected_roi_hints","flip_visible_frames","flip_display_votes","flip_display_candidate_count","front_face_attempts","front_face_recovered","front_mask_attempts","front_mask_recovered","front_rgb_attempts","front_rgb_recovered","near_top_attempts","near_top_refined","joint_top_attempts","joint_top_refined","tower_pose_ms","tower_pose_pnp_weight","tower_pose_aligned_bases"):
            print("  %s p50/p95=%s"%(k,describe(frames,k)))
        print("  tower_pose_pnp_rms_px p50/p95=%s"%describe([r for r in frames if r.get("tower_pose_source")=="DEPTH_PNP"],"tower_pose_pnp_rms_px"))
        if frames:
            print("  tower_pose_valid_fraction=%.3f"%(sum(r.get("tower_pose_valid")=="true" for r in frames)/len(frames)))
        print("  frontal_mask_recovery_samples=%d / %d"%(sum(v>0 for v in numeric(frames,"front_mask_recovered")),sum(v>0 for v in numeric(frames,"front_mask_attempts"))))
        print("  frontal_rgb_refinement_samples=%d / %d"%(sum(v>0 for v in numeric(frames,"front_rgb_recovered")),sum(v>0 for v in numeric(frames,"front_rgb_attempts"))))
        for key in ("orientation_reason","color_source","fusion_reason","size_reject_reason","top_missing_evidence","unknown_orientation_reason"):
            print("  instance_%s=%s"%(key,dict((v,n) for (k,v),n in instance_reasons.items() if k==key)))
        print("  near_top_refined_samples=%d"%len(near_top_samples))
        for k in ("near_top_rms_before_mm","near_top_rms_after_mm","near_top_shift_mm","near_top_angle_deg","near_top_faces","near_top_samples"):
            print("  %s p50/p95=%s"%(k,describe(near_top_samples,k)))
        print("  joint_top_refined_samples=%d"%len(joint_top_samples))
        for k in ("joint_top_rgb_before_px","joint_top_rgb_after_px","joint_top_depth_before_mm","joint_top_depth_after_mm","joint_top_edges","joint_top_hits"):
            print("  %s p50/p95=%s"%(k,describe(joint_top_samples,k)))
        done=numeric(stats,"geometry_completed_total")
        errors=numeric(stats,"geometry_errors_total")
        seq=numeric(frames,"sequence")
        sync_ok=sum(r.get("rgbd_sync") in ("EXACT","APPROX") for r in frames)
        ok=(len(stats)>=2 and len(set(seq))>=2 and len(done)>=2 and done[-1]>done[0]
            and len(errors)>=2 and errors[-1]==errors[0]
            and all(r.get("geometry_enabled")=="1" and r.get("render_enabled")==str(a.expect_render) for r in stats)
            and all(r.get("execution_authorized")=="false" for r in frames)
            and sync_ok>0)
        if a.expect_render==0:
            render=numeric(stats,"render_fps")
            ok=ok and len(render)==len(stats) and all(v==0 for v in render)
        track_ok = True
        if a.expect_track_reference:
            track_ok = bool(frames) and all(r.get("track_reference")==a.expect_track_reference for r in frames)
        if a.require_filter:
            track_ok = track_ok and any(v>0 for v in numeric(frames,"track_filtered_count"))
        if a.expect_track_reference or a.require_filter:
            print("[track] "+("REFERENCE_CHECK_PASS" if track_ok else "REFERENCE_CHECK_FAIL"))
        selected=[r.get("flip_preview_track_id","MISSING") for r in frames]
        actions=[r.get("flip_preview_action","MISSING") for r in frames]
        print("  flip_selected_id_transitions=%s"%sum(a!=b for a,b in zip(selected,selected[1:])))
        print("  flip_action_transitions=%s"%sum(a!=b for a,b in zip(actions,actions[1:])))
        if frames:
            print("  flip_display_current_fraction=%.3f"%(sum(r.get("flip_display_state")=="CURRENT" for r in frames)/len(frames)))
            print("  flip_display_matched_multiple_samples=%d"%sum(r.get("flip_display_association")=="MATCHED_AMONG_MULTIPLE" for r in frames))
        display=[r.get("flip_display_action","MISSING") for r in frames]
        print("  flip_display_action_transitions=%s"%sum(a!=b for a,b in zip(display,display[1:])))
        print("  flip_display_hold_age_ms p50/p95=%s"%describe([{"age":float(r["flip_display_age_ns"])/1e6} for r in frames if r.get("flip_display_state","").startswith("HOLD_") and r.get("flip_display_age_ns","").isdigit()],"age"))
        if a.expect_flip_track is not None:
            flip_ok = bool(frames) and all(x==str(a.expect_flip_track) for x in selected)
            flip_ok = flip_ok and any(r.get("flip_preview_state")=="READY" and
                r.get("flip_preview_action") in ("KEEP","QUARTER_TURN","HALF_TURN") for r in frames)
            print("[flip] "+("TARGET_CHECK_PASS" if flip_ok else "TARGET_CHECK_FAIL"))
            track_ok = track_ok and flip_ok
        print("[geometry] "+("LIFECYCLE_PASS" if ok else "LIFECYCLE_FAIL"))
        print("This is a sampled diagnostic lifecycle check, not an accuracy or full-frame delivery certification.")
        return 0 if ok and track_ok else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__=="__main__":
    raise SystemExit(main())
