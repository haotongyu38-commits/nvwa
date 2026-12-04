#!/usr/bin/env python3
"""B123 shadow audit: only unique completed acquisition/instance rows; no synthetic data."""
import argparse
import collections
import gzip
import json
import math

REQUIRED = (
    "b123_pnp_valid", "b123_pnp_reject_reason", "b123_pnp_points_used",
    "b123_pnp_reproj_median_px", "b123_pnp_reproj_max_px", "b123_pnp_mask_iou",
    "b123_pnp_vs_plane_angle_deg", "b123_pnp_center_mm", "b123_legacy_center_mm",
    "b123_center_delta_mm", "b123_pnp_solve_ms", "b123_pnp_ambiguous",
    "b123_kpt_order_defined",
)

def percentile(xs, q):
    xs = sorted(xs)
    if not xs:
        return None
    i = (len(xs)-1)*q
    a = int(i)
    return xs[a]+(xs[min(a+1,len(xs)-1)]-xs[a])*(i-a)

def numeric(r, key):
    try:
        x = float(r[key])
        return x if math.isfinite(x) and x >= 0 else None
    except (KeyError, ValueError, TypeError):
        return None

def dist(rows,key):
    xs = [x for r in rows if (x:=numeric(r,key)) is not None]
    return {"n":len(xs),"p50":percentile(xs,.5),"p95":percentile(xs,.95),"max":max(xs,default=None)}

def ratio(n,d):
    return {"n":n,"denominator":d,"rate":n/d if d else None}

def load(path):
    frames,rows,sampling,duplicates={}, {}, {}, 0
    opener=gzip.open if path.endswith(".gz") else open
    with opener(path,"rt",encoding="utf-8") as f:
        for line in f:
            e=json.loads(line)
            if e.get("topic")!="/br/diagnostics/b54_trace":
                continue
            data=[(r["name"],dict(r["values"])) for r in e.get("rows",[])]
            meta=next((r for n,r in data if n=="b123/shadow/frame"),None)
            if meta is None:
                continue
            seq=meta["sequence"]
            frames[seq]=meta
            for name,r in data:
                if name.startswith("b123/shadow/sampling/"):
                    sampling.setdefault((seq,name),{"instance":name,**r})
                    continue
                if not name.startswith("b123/shadow/instance/") and name!="b123/shadow/no_instance":
                    continue
                key=(seq,name)
                if key in rows:
                    duplicates+=1
                    continue
                rows[key]={"instance":name,**r,"queue_status":meta.get("queue_status","UNKNOWN")}
    return frames,list(rows.values()),duplicates,list(sampling.values())

def yaw_values(row):
    try:
        vals=[float(x) for x in row["b123_pnp_yaw_rms_px"].split(",")]
        return vals if len(vals)==4 and all(math.isfinite(x) and x>=0 for x in vals) else None
    except (KeyError, ValueError, TypeError):
        return None

def yaw_gap(row):
    x=numeric(row,"b123_pnp_yaw_gap_pct")
    if x is not None:
        return x
    v=yaw_values(row)
    if v is None:
        return None
    a,b,*_=sorted(v)
    return 100*(b-a)/a if a>1e-6 else 0.0 if b-a<=1e-6 else None

def summarize(frames,all_rows,dup=0,sampling=()):
    if not frames:
        raise SystemExit("No B123 shadow frames: check branch and B123_SHADOW=1")
    rows=[r for r in all_rows if r["instance"].startswith("b123/shadow/instance/")]
    good=[r for r in rows if r.get("b123_pnp_valid")=="true" and
          numeric(r,"b123_pnp_points_used") in (4,5,6,7,8)]
    ambiguous=[r for r in good if r.get("b123_pnp_ambiguous")=="true"]
    fields_missing=collections.Counter(k for r in all_rows for k in REQUIRED if k not in r)
    stamps=[int(f["stamp_ns"]) for f in frames.values() if f.get("stamp_ns","").isdigit()]
    good_frames={r["sequence"] for r in good}
    amb_frames={r["sequence"] for r in ambiguous}
    # Old logs lack phase bits. Only a PROCESSED frame with a real
    # instance entered solve; old duration cannot isolate the OpenCV call.
    entered=[r for r in rows if r.get("queue_status")=="PROCESSED" and
             r.get("b123_pnp_entered_solve","true")=="true"]
    cv_entered=[r for r in entered if r.get("b123_pnp_entered_opencv")=="true"]
    independent=[r for r in good if r.get("b123_depth_seed_independent")=="true"]
    comparable=[r for r in good if numeric(r,"b123_nominal_mm") is not None and
                numeric(r,"b123_nominal_mm")==numeric(r,"b123_legacy_edge_mm")]
    refined=[r for r in comparable if r.get("b123_legacy_kpt_dependency")=="SHARED_OR_POSSIBLY_SHARED"]
    clean=[r for r in comparable if r.get("b123_legacy_kpt_dependency")=="NO_KEYPOINT_REFINEMENT"]
    rows_per_frame=collections.Counter(r["sequence"] for r in rows)
    expected=sum(int(f.get("raw_seg_count","0")) for f in frames.values())
    missing=sum(max(0,int(f.get("raw_seg_count","0"))-rows_per_frame[seq]) for seq,f in frames.items())
    zero=[r for r in rows if numeric(r,"b123_pnp_points_used")==0]
    zero_reason=collections.Counter()
    for r in zero:
        if r.get("queue_status")!="PROCESSED":
            zero_reason["NOT_EVALUATED_"+str(r.get("queue_status","UNKNOWN"))]+=1
        elif numeric(r,"b123_kpt_final_count") not in (0,None):
            zero_reason["NOT_ZERO_RAW_KEYPOINTS"]+=1
        else:
            zero_reason[r.get("b123_kpt_zero_reason","UNKNOWN_OLD_LOG")]+=1
    yaw_rows=[{"gap":yaw_gap(r),**{str(i):v for i,v in enumerate(yaw_values(r) or [])}} for r in good]
    worst=collections.Counter(str(int(x)) for r in good if (x:=numeric(r,"b123_pnp_worst_point_index")) in range(8))
    worst_high=collections.Counter(str(int(x)) for r in good if
        (numeric(r,"b123_pnp_reproj_max_px") or 0)>6. and (x:=numeric(r,"b123_pnp_worst_point_index")) in range(8))
    plane=[r for r in good if numeric(r,"b123_pnp_vs_plane_angle_deg") is not None]
    p95=dist(plane,"b123_pnp_vs_plane_angle_deg")["p95"]
    def angle_group(threshold):
        group=[r for r in plane if threshold is not None and numeric(r,"b123_pnp_vs_plane_angle_deg")>threshold]
        return {"threshold_deg":threshold,"count":len(group),"reproj_median_px":dist(group,"b123_pnp_reproj_median_px"),
                "reproj_max_px":dist(group,"b123_pnp_reproj_max_px"),"mask_iou":dist(group,"b123_pnp_mask_iou")}
    output={
        "unique_completed_frames":len(frames),
        "duration_s":(max(stamps)-min(stamps))/1e9 if stamps else None,
        "duplicate_rows_removed":dup,
        "empty_instance_frames":sum(f.get("raw_seg_count")=="0" for f in frames.values()),
        "queue_status":dict(collections.Counter(f.get("queue_status") for f in frames.values())),
        "all_instance_rows":len(rows),
        "missing_required_fields":dict(fields_missing),
        "valid_instance_rate":ratio(len(good),len(rows)+missing),
        "valid_instance_rate_logged_only":ratio(len(good),len(rows)),
        "expected_raw_instances":expected,
        "instance_log_coverage":ratio(len(rows),len(rows)+missing),
        "valid_below_four_excluded":sum(r.get("b123_pnp_valid")=="true" and numeric(r,"b123_pnp_points_used") not in (4,5,6,7,8) for r in rows),
        "valid_frame_rate":ratio(len(good_frames),len(frames)),
        "ambiguous_rate_among_solved":ratio(len(ambiguous),len(good)),
        "ambiguous_flags_among_valid":dict(collections.Counter(r.get("b123_pnp_ambiguous","MISSING") for r in good)),
        "reasons_among_valid":dict(collections.Counter(r.get("b123_pnp_reject_reason","MISSING") for r in good)),
        "yaw_rms_px_by_candidate":{str(i):dist(yaw_rows,str(i)) for i in range(4)},
        "yaw_gap_percent":dist(yaw_rows,"gap"),
        "yaw_index_counts":dict(collections.Counter(r.get("b123_pnp_yaw_index","MISSING") for r in good)),
        "points_used_zero":ratio(len(zero),len(rows)),
        "frames_with_any_zero_points":ratio(len({r["sequence"] for r in zero}),len(frames)),
        "no_instance_frames":sum(f.get("raw_seg_count")=="0" for f in frames.values()),
        "points_used_zero_reasons":dict(zero_reason),
        "zero_final_kpt_reasons":dict(collections.Counter(r.get("b123_kpt_zero_reason","UNKNOWN_OLD_LOG") for r in all_rows if numeric(r,"b123_kpt_final_count")==0)),
        "point_count_histogram":dict(collections.Counter(r.get("b123_pnp_points_used","MISSING") for r in rows)),
        "worst_point_index_counts":dict(worst),
        "worst_point_gt6px_index_counts":dict(worst_high),
        "worst_point_by_index":{str(i):{"error_px":dist([r for r in good if numeric(r,"b123_pnp_worst_point_index")==i],"b123_pnp_worst_point_px"),
          "confidence":dist([r for r in good if numeric(r,"b123_pnp_worst_point_index")==i],"b123_pnp_worst_point_conf")} for i in range(8)},
        "ransac_inlier_count":dist(good,"b123_pnp_inlier_count"),
        "plane_angle_gt10":angle_group(10.),
        "plane_angle_gt14_8":angle_group(14.8),
        "plane_angle_above_current_p95":angle_group(p95),
        "ambiguous_frame_rate":ratio(len(amb_frames),len(frames)),
        "reject_reasons":dict(collections.Counter(r.get("b123_pnp_reject_reason") for r in rows)),
        "order_defined_rate":ratio(sum(r.get("b123_kpt_order_defined")=="true" for r in rows),len(rows)),
        "reproj_median_px":dist(good,"b123_pnp_reproj_median_px"),
        "reproj_max_px":dist(good,"b123_pnp_reproj_max_px"),
        "mask_iou":dist(good,"b123_pnp_mask_iou"),
        "plane_angle_deg":dist(good,"b123_pnp_vs_plane_angle_deg"),
        "center_delta_mm":dist(good,"b123_center_delta_mm"),
        "solve_ms":dist(entered,"b123_pnp_solve_ms"),
        "entered_solve":ratio(len(entered),len(rows)),
        "entered_opencv":ratio(len(cv_entered),len(rows)),
        "opencv_ransac_ms":dist(cv_entered,"b123_pnp_opencv_ms"),
        "instance_eval_ms":dist([r for r in rows if r.get("queue_status")=="PROCESSED"],"b123_instance_eval_ms"),
        "queue_wait_ms":dist([r for r in rows if r.get("queue_status")=="PROCESSED"],"b123_queue_wait_ms"),
        "independent_depth_seed_center_delta_mm":dist(independent,"b123_depth_seed_delta_mm"),
        "shared_or_possible_legacy_center_delta_mm":dist(refined,"b123_center_delta_mm"),
        "no_keypoint_refinement_legacy_center_delta_mm":dist(clean,"b123_center_delta_mm"),
        "same_nominal_legacy_comparisons":len(comparable),
        "sampling_rows":len(sampling),
        "sampling_reject_reasons":dict(collections.Counter(r.get("reject_reason","MISSING") for r in sampling)),
        "sampling_reject_by_seg_class":{cls:dict(collections.Counter(r.get("reject_reason","MISSING") for r in sampling if r.get("seg_class")==cls)) for cls in ("0","1","2")},
        "sampling_points_low":{key:dist([r for r in sampling if r.get("reject_reason")=="POINTS_LOW"],key)
          for key in ("depth_sampling_stride","depth_sampling_probes","depth_sampling_raw_valid","depth_sampling_eroded_valid","depth_sampling_actual","depth_sampling_coverage_cells_16")},
        "legacy_kpt_dependency":dict(collections.Counter(r.get("b123_legacy_kpt_dependency","UNKNOWN_OLD_LOG") for r in rows)),
        "roi_stage":dict(collections.Counter(r.get("b123_roi_stage","UNKNOWN_OLD_LOG") for r in rows)),
        "missing_instance_rows":missing,
        "by_points":{},
        "by_nominal":{},
    }
    for count in range(4,9):
        group=[r for r in rows if numeric(r,"b123_pnp_points_used")==count]
        valid=[r for r in group if r.get("b123_pnp_valid")=="true"]
        output["by_points"][str(count)]={"valid":ratio(len(valid),len(group)),
            "reproj_median_px":dist(valid,"b123_pnp_reproj_median_px"),
            "reproj_max_px":dist(valid,"b123_pnp_reproj_max_px")}
    for edge in (200,350):
        group=[r for r in rows if numeric(r,"b123_nominal_mm")==edge]
        valid=[r for r in group if r.get("b123_pnp_valid")=="true"]
        output["by_nominal"][str(edge)]={"valid":ratio(len(valid),len(group)),
            "reproj_median_px":dist(valid,"b123_pnp_reproj_median_px"),
            "mask_iou":dist(valid,"b123_pnp_mask_iou"),
            "plane_angle_deg":dist(valid,"b123_pnp_vs_plane_angle_deg"),
            "center_delta_mm":dist(valid,"b123_center_delta_mm")}
    return output

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("log")
    p.add_argument("--out",help="Write all unique raw rows including sampling as JSONL (new file)")
    a=p.parse_args()
    frames,all_rows,dup,sampling=load(a.log)
    output=summarize(frames,all_rows,dup,sampling)
    print(json.dumps(output,indent=2,ensure_ascii=False,allow_nan=False))
    if a.out:
        with open(a.out,"x",encoding="utf-8") as f:
            for r in all_rows+sampling:
                f.write(json.dumps(r,ensure_ascii=False)+"\n")
    if output["missing_required_fields"]:
        raise SystemExit("Required field coverage incomplete")
if __name__=="__main__":
    main()
