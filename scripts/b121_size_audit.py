#!/usr/bin/env python3
"""Analyze unique geometry frames. Nominal CAD size is never a measurement.

Use --static --limit 100 on an independently static acquisition interval.
Network/accepted-CAD classes are proxies, not ground-truth object labels.
Full-support face extents are still estimates, not certified physical edges.
"""
import argparse
import collections as C
import gzip
import json
import math
import statistics as S


def num(value):
    try:
        v=float(value)
        return v if math.isfinite(v) else None
    except (ValueError,TypeError):
        return None


def vec(value,n):
    try:
        v=[float(x) for x in value.split(",")]
        return v if len(v)==n and all(map(math.isfinite,v)) else None
    except (ValueError,AttributeError):
        return None


def distribution(values):
    a=sorted(values)
    if not a:
        return {"n":0}
    return {"n":len(a),"mean":S.mean(a),"sd":S.stdev(a) if len(a)>1 else None,
            "p5":a[math.ceil(.05*len(a))-1],"p50":S.median(a),
            "p95":a[math.ceil(.95*len(a))-1],"min":a[0],"max":a[-1]}


def read_frames(paths,first,last,limit):
    frames={}; sessions=set()
    for path in paths:
        with (gzip.open(path,"rt") if path.endswith(".gz") else open(path,encoding="utf-8")) as f:
            for line in f:
                e=json.loads(line)
                if e.get("kind")=="session":
                    sessions.add((e.get("start_unix_ns"),e.get("git_commit")))
                if e.get("topic")!="/br/diagnostics/b54_trace":
                    continue
                rows=[(r["name"],dict(r["values"])) for r in e.get("rows",[])]
                meta=next((d for n,d in rows if n=="b54/trace/geometry"),None)
                if meta is None:
                    continue
                seq=int(meta["sequence"])
                if (first is not None and seq<first) or (last is not None and seq>last):
                    continue
                if seq in frames and frames[seq]!=rows:
                    raise ValueError(f"Conflicting duplicate geometry sequence {seq}")
                frames[seq]=rows
    if len(sessions)>1 or not frames:
        raise ValueError("Supply one nonempty session, with its rotation segments only")
    seqs=sorted(frames)
    if limit is not None:
        seqs=seqs[:limit]
    return sessions,[(i,frames[i]) for i in seqs]


def audit(paths,first=None,last=None,limit=None,static=False):
    sessions,frames=read_frames(paths,first,last,limit)
    counters=C.defaultdict(C.Counter); reasons=C.Counter(); configs=C.Counter()
    groups=C.defaultdict(list); faces=C.Counter(); types=C.defaultdict(C.Counter)
    for seq,rows in frames:
        d=next((v for n,v in rows if n=="b53/frame"),{})
        for key in ("size_rejected_pose","size_rejected_seg","pose_top_recovery_size_reject",
                    "pose_top_recovery_attempted","size_audit_pose_explained_by_base",
                    "size_audit_pose_associated_top_veto"):
            x=num(d.get(key))
            if x is not None:
                counters[key]["present_frames"]+=1
                counters[key]["positive_frames"]+=int(x>0)
                counters[key]["event_count"]+=int(x)
        if "size_audit_intrinsics" in d:
            configs[json.dumps({k:v for k,v in d.items() if k.startswith("size_audit_") and
                               k not in ("size_audit_pose_explained_by_base","size_audit_pose_associated_top_veto")},sort_keys=True)]+=1
        for key,value in d.items():
            if key.startswith("b121_attempt_type_"):
                t=types[value];t["attempts"]+=1
                if d.get("b121_accept_stage") not in ("SEED_ONLY","NOT_RUN",None):
                    t["non_seed_attempts"]+=1
                    t["accepted"]+=int(d.get("b121_accepted","0"))
        # Frame-level medians avoid treating several edges on one face as
        # independent time samples. Individual faces remain diagnostic counts.
        per=C.defaultdict(list)
        for name,r in rows:
            if not name.startswith("b53/instance/"):
                continue
            raw=r.get("size_audit_mask_source",r.get("physical_source"))=="RAW_MASK"
            if not raw or r.get("inferred")=="true":
                continue
            group="network_seg_"+r.get("seg_class","UNKNOWN")
            reasons[group+"/"+r.get("size_reject_reason","MISSING")]+=1
            nominal=num(r.get("cad_edge_mm"))
            labels=[group]
            if nominal in (200.,350.):
                labels.append("accepted_cad_nominal_"+str(int(nominal)))
            for label in labels:
                c=counters[label];c["instances"]+=1
                c["cad_available"]+=int(nominal in (200.,350.))
                c["top_veto"]+=int(r.get("size_audit_top_veto",r.get("top_rejected"))=="true")
                if r.get("size_audit_base_fit") is not None:
                    c["fit_audit_instances"]+=1
                    c["base_fit_measured"]+=int(r["size_audit_base_fit"]=="MEASURED")
                    c["top_fit_measured"]+=int(r.get("size_audit_top_fit")=="MEASURED")
                for k in ("outline_mm","supported_span_mm","longest_mm","size_audit_median_z_m"):
                    v=num(r.get(k))
                    if v is not None and v>0:per[label+"/"+k].append(v)
                for k,v in r.items():
                    if not k.startswith("size_audit_face_") or not k[len("size_audit_face_"):].isdigit():
                        continue
                    vals=dict(x.split("=",1) for x in v.split() if "=" in x)
                    edge=vec(vals.get("edges_mm"),4); untrim=vec(vals.get("untrimmed_mm"),2)
                    faces[label+"/all"]+=1
                    if edge is None or vals.get("sides")!="1111" or vals.get("corners")!="1111" or r.get("size_audit_clipped")!="false":
                        continue
                    faces[label+"/four_sides_four_corners_unclipped"]+=1
                    width=(edge[0]+edge[2])/2; height=(edge[1]+edge[3])/2
                    per[label+"/supported_face_short_mm"].append(min(width,height))
                    per[label+"/supported_face_long_mm"].append(max(width,height))
                    if untrim is not None and min(untrim)>0:
                        per[label+"/trim_width_loss_mm"].append(untrim[0]-width)
                        per[label+"/trim_height_loss_mm"].append(untrim[1]-height)
                    if nominal in (200.,350.) and label.startswith("accepted_cad"):
                        per[label+"/face_max_abs_error_mm"].append(max(abs(width-nominal),abs(height-nominal)))
        for k,v in per.items():
            # Worst full-face discrepancy within each frame; other metrics median.
            groups[k].append(max(v) if k.endswith("face_max_abs_error_mm") else S.median(v))
    seqs=[i for i,_ in frames]
    return {"sessions":[list(v) for v in sessions],"unique_frames":len(frames),
            "first":seqs[0],"last":seqs[-1],"sequence_gaps":seqs[-1]-seqs[0]+1-len(seqs),
            "static_declared":static,"counters":{k:dict(v) for k,v in sorted(counters.items())},
            "size_reasons":dict(reasons),"face_counts":dict(faces),
            "frame_distributions":{k:distribution(v) for k,v in sorted(groups.items())},
            "calibration_configurations":[{"fields":json.loads(k),"frames":v} for k,v in configs.items()],
            "tracking_by_type":{k:{**dict(v),"accept_rate":v["accepted"]/v["non_seed_attempts"] if v["non_seed_attempts"] else None} for k,v in types.items()},
            "limitations":"Old logs may lack raw face and calibration audit. Do not infer depth-scale bias from a trimmed visible outline, nominal CAD edge or unlabelled moving data. The static flag is an operator declaration."}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("logs",nargs="+")
    p.add_argument("--first",type=int);p.add_argument("--last",type=int)
    p.add_argument("--limit",type=int);p.add_argument("--static",action="store_true")
    p.add_argument("--out")
    a=p.parse_args()
    if a.limit is not None and a.limit<=0:p.error("--limit must be positive")
    result=audit(a.logs,a.first,a.last,a.limit,a.static)
    content=json.dumps(result,ensure_ascii=False,indent=2)
    if a.out:
        with open(a.out,"x",encoding="utf-8") as f:f.write(content+"\n")
    print(content)


if __name__=="__main__":
    main()
