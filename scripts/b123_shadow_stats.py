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
    frames,rows,duplicates={}, {}, 0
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
                if not name.startswith("b123/shadow/instance/") and name!="b123/shadow/no_instance":
                    continue
                key=(seq,name)
                if key in rows:
                    duplicates+=1
                    continue
                rows[key]={"instance":name,**r}
    return frames,list(rows.values()),duplicates

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("log")
    p.add_argument("--out",help="Write all unique raw rows as JSONL (new file)")
    a=p.parse_args()
    frames,all_rows,dup=load(a.log)
    if not frames:
        raise SystemExit("No B123 shadow frames: check branch and B123_SHADOW=1")
    rows=[r for r in all_rows if r["instance"].startswith("b123/shadow/instance/")]
    good=[r for r in rows if r.get("b123_pnp_valid")=="true"]
    ambiguous=[r for r in good if r.get("b123_pnp_ambiguous")=="true"]
    fields_missing=collections.Counter(k for r in all_rows for k in REQUIRED if k not in r)
    stamps=[int(f["stamp_ns"]) for f in frames.values() if f.get("stamp_ns","").isdigit()]
    good_frames={r["sequence"] for r in good}
    amb_frames={r["sequence"] for r in ambiguous}
    output={
        "unique_completed_frames":len(frames),
        "duration_s":(max(stamps)-min(stamps))/1e9 if stamps else None,
        "duplicate_rows_removed":dup,
        "empty_instance_frames":sum(f.get("raw_seg_count")=="0" for f in frames.values()),
        "queue_status":dict(collections.Counter(f.get("queue_status") for f in frames.values())),
        "all_instance_rows":len(rows),
        "missing_required_fields":dict(fields_missing),
        "valid_instance_rate":ratio(len(good),len(rows)),
        "valid_frame_rate":ratio(len(good_frames),len(frames)),
        "ambiguous_rate_among_solved":ratio(len(ambiguous),len(good)),
        "ambiguous_frame_rate":ratio(len(amb_frames),len(frames)),
        "reject_reasons":dict(collections.Counter(r.get("b123_pnp_reject_reason") for r in rows)),
        "order_defined_rate":ratio(sum(r.get("b123_kpt_order_defined")=="true" for r in rows),len(rows)),
        "reproj_median_px":dist(good,"b123_pnp_reproj_median_px"),
        "reproj_max_px":dist(good,"b123_pnp_reproj_max_px"),
        "mask_iou":dist(good,"b123_pnp_mask_iou"),
        "plane_angle_deg":dist(good,"b123_pnp_vs_plane_angle_deg"),
        "center_delta_mm":dist(good,"b123_center_delta_mm"),
        "solve_ms":dist(rows,"b123_pnp_solve_ms"),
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
    print(json.dumps(output,indent=2,ensure_ascii=False,allow_nan=False))
    if a.out:
        with open(a.out,"x",encoding="utf-8") as f:
            for r in all_rows:
                f.write(json.dumps(r,ensure_ascii=False)+"\n")
    if fields_missing:
        raise SystemExit("Required field coverage incomplete")
if __name__=="__main__":
    main()
