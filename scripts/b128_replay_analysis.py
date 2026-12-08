#!/usr/bin/env python3
"""Trace-only bottleneck report; no ROS, model, camera or threshold changes."""
import argparse
import collections
import csv
import gzip
import hashlib
import json
import math
from pathlib import Path
import statistics

BINS=("<1","1-1.5","1.5-2","2-2.5","2.5-3","3-4","other","unknown")
# These measured intervals overlap; never sum all of them as a critical path.
STAGES=("rgb_rx_to_dispatch_ms","dispatch_preprocess_ms","preprocess_to_pair_done_ms",
        "pair_done_to_geometry_ms","pair_done_to_roi_ms","roi_stage_ms",
        "roi_done_to_geometry_ms","primary_geometry_ms","rgbd_recovery_ms",
        "size_border_audit_ms","face_grid_audit_ms","b121_solver_ms",
        "b121_track_ms","tower_pose_solver_ms","tower_pose_ms",
        "track_motion_diagnostic_ms")
FIELDS=("geom_fail_reason","geom_stage","geom_far_reason","b128_metric_rect_reason",
        "size_reject_reason","orientation_reason","rigid_filter_reason","fusion_reason")
EVIDENCE=("geom_mask_source","geom_mask_sampled","geom_mask_raw_valid","geom_mask_eroded_valid",
          "geom_plane_max_hits","geom_plane_max_fraction","geom_fit_input",
          "b128_metric_rect_support","b128_metric_rect_wh_mm","b128_metric_rect_plane_cover",
          "b128_metric_rect_foreign","b128_metric_rect_surface_coverage",
          "b128_metric_rect_mask_iou","b128_metric_rect_top_veto_input","physical_source",
          "far_mask_inlier_fraction","far_mask_rms_mm","size_audit_top_veto",
          "size_audit_clipped","cad_edge_mm","geom_cad_available")
GUIDE={
 "geom_fail_reason:NO_QUAD":"检查失败帧的掩码轮廓、有效深度点、投影平面与四边形拟合；不要直接放宽全部形状门限。",
 "geom_fail_reason:NO_CAD":"检查有平面但无CAD的实例，区分尺寸歧义、轴向与几何拟合；查看审计字段。",
 "geom_fail_reason:CLIPPED":"检查框是否贴边，区分真实视野裁切与分割缺失；不可假设不可见面。",
 "geom_fail_reason:NO_VERIFIED_SQUARE":"检查平面尺度与方形支持证据，先做分距离消融。",
 "geom_fail_reason:SIZE_VETO":"检查实测跨度和200/350mm分类冲突，保留物理尺寸约束。",
 "geom_far_reason:MASK_IOU":"检查真实分割轮廓与CAD投影的IoU及遮挡；用失败帧做定向验证，不全局降阈值。",
 "geom_far_reason:MASK_CONCAVITY":"检查同色粘连、遮挡与分割凹陷，优先改善实例分离。",
 "b128_metric_rect_reason:RECT_SUPPORT":"检查边/角/内部网格支持分布与投影坐标；区分单边缺失和多边缺失。",
 "b128_metric_rect_reason:CLOUD_COVERAGE":"核对plane_cover、foreign、surface_coverage，区分平面漏覆盖和外来点污染。",
 "b128_metric_rect_reason:METRIC_SIZE":"核对wh_mm与名义尺寸、top_veto_input，按尺寸区间统计，不直接扩大接受范围。",
 "b128_metric_rect_reason:BUDGET":"定位同帧几何耗时与恢复调度竞争；先优化冗余工作，再考虑预算变化。",
 "geom_fail_reason:BUDGET":"定位几何候选排序、耗时长尾及恢复预算；检查是否饥饿。"}
def num(v):
    try:
        x=float(v)
        return x if math.isfinite(x) else None
    except (ValueError,TypeError):
        return None
def bin_for(v):
    x=num(v)
    if x is None:return "unknown"
    for lo,hi,k in ((0,1,"<1"),(1,1.5,"1-1.5"),(1.5,2,"1.5-2"),(2,2.5,"2-2.5"),(2.5,3,"2.5-3"),(3,4.000001,"3-4")):
        if lo<=x<hi:return k
    return "other"
def stats(items):
    vals=sorted(x for _,x in items)
    if not vals:return {"n":0}
    return {"n":len(vals),"mean":statistics.fmean(vals),"p50":statistics.median(vals),
            "p95":vals[math.ceil(.95*len(vals))-1],"max":vals[-1],
            "over_12ms":sum(x>12 for x in vals),"over_24ms":sum(x>24 for x in vals),
            "slowest":[{"frame_id":i,"ms":x} for i,x in sorted(items,key=lambda v:-v[1])[:10]]}
def analyze(rows, run_dir):
    timing=collections.defaultdict(list)
    buckets={k:collections.Counter() for k in BINS}
    reasons=collections.defaultdict(collections.Counter)
    samples=collections.defaultdict(list)
    audit=collections.Counter()
    frame_counts=collections.Counter()
    frames=0
    first_ns=last_ns=None
    csv_path=run_dir/"instance_diagnostics.csv"
    # Each row is a diagnostic record, not a distinct ground-truth object.
    columns=["frame_id","stamp_ns","row","grade","distance_m","distance_bin","bbox","noninferred_cad"]+list(FIELDS)+list(EVIDENCE)
    with csv_path.open("w",encoding="utf-8",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=columns)
        writer.writeheader()
        for frame in rows:
            i=frame["frame_id"];frames+=1
            if i!=frames-1:raise ValueError("Noncontiguous trace frame IDs")
            status=frame["status"]
            meta=next((s["values"] for s in status if s["name"]=="b54/trace/geometry"),{})
            summary=next((s["values"] for s in status if s["name"]=="b53/frame"),{})
            if not meta:raise ValueError(f"Frame {i} missing geometry trace")
            tick=num(meta.get("monotonic_ns"))
            if tick is not None:
                if first_ns is None:first_ns=tick
                last_ns=tick
            for k,v in [("geometry_ms",meta.get("geometry_ms")),("step_wall_ms",frame.get("wall_ms"))]+[(k,summary.get(k)) for k in STAGES]+[(k,frame.get(k)) for k in ("clock_ack_ms","info_ack_ms","depth_ack_ms","input_prepare_ms")]:
                x=num(v)
                if x is not None and x>=0:timing[k].append((i,x))
            for k in ("pose_ok","seg_ok"):
                frame_counts[k+"_"+meta.get(k,"unknown")]+=1
            for k in ("pose_count","seg_count"):
                x=num(meta.get(k))
                if x is not None:frame_counts[k+"_total"]+=int(x)
            frame_counts["full_metric_frames"]+=summary.get("tower_display_metric_full_current")=="true"
            frame_counts["metric_preview_frames"]+=(num(summary.get("b128_metric_rect_supported")) or 0)>0
            for k in ("geometry_attempted","geometry_budget_skipped","far_mask_attempts","far_mask_recovered","b128_metric_rect_attempts","b128_metric_rect_supported"):
                x=num(summary.get(k))
                if x is not None:frame_counts[k+"_sum"]+=int(x)
            for s in status:
                n=s["name"];v=s["values"]
                if n=="b54/trace/geometry_audit":
                    audit["rows"]+=1
                    audit[v.get("geom_fail_reason","MISSING_REASON")]+=1
                    continue
                if n.startswith("b53/instance/"):grade="ordinary"
                elif n.startswith("b54/inferred_display/"):grade="inferred"
                else:continue
                z=v.get("size_audit_median_z_m")
                if num(z) is None:z=v.get("b128_metric_rect_z")
                b=bin_for(z)
                measured=grade=="ordinary" and v.get("inferred")=="false" and num(v.get("cad_edge_mm")) is not None
                buckets[b][grade]+=1
                buckets[b]["noninferred_cad"]+=measured
                buckets[b]["metric_preview"]+=v.get("b128_metric_rect_preview")=="true"
                record={"frame_id":i,"stamp_ns":frame["stamp_ns"],"row":n,"grade":grade,
                        "distance_m":z,"distance_bin":b,"bbox":v.get("bbox",""),
                        "noninferred_cad":int(measured)}
                record.update({k:v.get(k,"") for k in FIELDS+EVIDENCE})
                writer.writerow(record)
                for k in FIELDS:
                    value=v.get(k)
                    if not value:continue
                    key=k+":"+value
                    reasons[grade][key]+=1
                    reasons[grade+"@"+b][key]+=1
                    if key in GUIDE and len(samples[grade+"@"+b+"|"+key])<5:
                        samples[grade+"@"+b+"|"+key].append(record)
    if not frames:raise ValueError("No geometry frames")
    priorities=[]
    # Rank within each family; the same instance can fail several gates.
    for field in ("geom_fail_reason","geom_far_reason","b128_metric_rect_reason"):
        for key,n in reasons["ordinary"].most_common():
            if key.startswith(field+":") and key in GUIDE:
                priorities.append({"family":field,"reason":key.split(":",1)[1],
                    "ordinary_rows":n,"inferred_rows":reasons["inferred"][key],
                    "ordinary_by_distance":{b:reasons["ordinary@"+b][key] for b in BINS},
                    "suggestion":GUIDE[key]})
    timing_report={k:stats(v) for k,v in timing.items()}
    report={"frames":frames,"distance_bins":{k:dict(v) for k,v in buckets.items()},
            "frame_counters":dict(frame_counts),"geometry_audit_separate":dict(audit),
            "reason_counts":{k:dict(v) for k,v in reasons.items()},
            "timing_ms":timing_report,"priorities":priorities,"example_rows":dict(samples),
            "trace_span_s":(last_ns-first_ns)/1e9 if first_ns is not None and last_ns is not None and last_ns>=first_ns else None,
            "limitations":"Diagnostic row counts, not labeled accuracy. Ordinary/inferred/audit populations are separate. Timing intervals overlap; not additive. Missing fields are unmeasured."}
    (run_dir/"bottlenecks.json").write_text(json.dumps(report,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    md=["# 回放瓶颈与算法优化报告","",f"完整几何帧：{frames}","",
        "## 1. 距离与非推断CAD产出","",
        "|距离(m)|普通实例|非推断CAD|产出比例|推断显示|米制预览|","|---|---:|---:|---:|---:|---:|"]
    for b in BINS:
        x=buckets[b];n=x["ordinary"];cad=x["noninferred_cad"]
        ratio=f"{100*cad/n:.1f}%" if n else "无样本"
        md.append(f"|{b}|{n}|{cad}|{ratio}|{x['inferred']}|{x['metric_preview']}|")
    md+=["","普通实例不是标注真值；比例不是识别准确率。样本少的距离段不能外推。","",
         "## 2. 耗时瓶颈与长尾","",
         "|阶段|样本|均值(ms)|P95(ms)|最大(ms)|最慢帧|","|---|---:|---:|---:|---:|---:|"]
    for k,x in sorted(timing_report.items(),key=lambda v:-v[1]["p95"]):
        md.append(f"|{k}|{x['n']}|{x['mean']:.3f}|{x['p95']:.3f}|{x['max']:.3f}|{x['slowest'][0]['frame_id']}|")
    md+=["","阶段有嵌套/重叠，不能直接累加；step_wall_ms不包括旧版逐帧时钟等待。未记录的阶段不作估计。"]
    if report["trace_span_s"] is not None:md.append(f"首末几何trace单调时钟间隔：{report['trace_span_s']:.3f}s（不含启动）。")
    md+=["","## 3. 按失败类别给出优化方向",""]
    if not priorities:md.append("没有可匹配的已知诊断原因；查看CSV及原始trace。")
    for x in priorities:
        key=x["family"]+":"+x["reason"]
        dist=", ".join(f"{b}m:{n}" for b,n in x["ordinary_by_distance"].items() if n)
        md.append(f"- {key}：普通 {x['ordinary_rows']}，推断 {x['inferred_rows']}；距离 {dist or '无'}。{x['suggestion']}")
        ex=[]
        for b in BINS:
            ex.extend(samples.get("ordinary@"+b+"|"+key,[])[:1])
        if ex:md.append("  样例："+ "；".join(f"帧 {e['frame_id']} {e['row']} z={e['distance_m']} bbox={e['bbox']}" for e in ex))
    md+=["","各失败族独立统计，同一实例可能出现在多组；SKIP_*等未尝试状态不等价于失败。完整计数见JSON。",
         "","## 4. 后续回归验收","",
         "固定同一数据集和模型哈希，一次只改一个算法因素；比较分距离普通CAD产出、推断数量、失败原因、几何P95与长尾帧。没有真值时不得宣称准确率提升。",
         "","逐帧证据：instance_diagnostics.csv；结构化报告：bottlenecks.json。"]
    (run_dir/"bottlenecks.md").write_text("\n".join(md)+"\n",encoding="utf-8")
    return report

def analyze_run(run_dir):
    run_dir=Path(run_dir)
    manifest=json.loads((run_dir/"run.json").read_text())
    trace=run_dir/"geometry.jsonl.gz"
    if not manifest.get("complete"):raise ValueError("Run incomplete; not eligible for analysis")
    digest=hashlib.sha256()
    with trace.open("rb") as fh:
        for chunk in iter(lambda:fh.read(1024*1024),b""):digest.update(chunk)
    if digest.hexdigest()!=manifest.get("geometry_sha256"):raise ValueError("Trace checksum mismatch")
    with gzip.open(trace,"rt",encoding="utf-8") as fh:
        report=analyze(map(json.loads,fh),run_dir)
    if report["frames"]!=manifest["expected_frames"]:raise ValueError("Trace frame count mismatch")
    report["performance_comparable"]=manifest.get("performance_comparable",not manifest.get("video_mode",False))
    if not report["performance_comparable"]:
        path=run_dir/"bottlenecks.md"
        path.write_text("> 视频回放：耗时仅供诊断，不可用作性能验收或基线对比。\n\n"+path.read_text(encoding="utf-8"),encoding="utf-8")
    (run_dir/"bottlenecks.json").write_text(json.dumps(report,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    return report

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir",type=Path)
    args=parser.parse_args()
    analyze_run(args.run_dir)
    print("Bottleneck report:",args.run_dir/"bottlenecks.md")
