#!/usr/bin/env python3
"""Audit explicitly labelled camera-motion segments, never infer static from boxes.
Run: python3 scripts/b54_motion_audit.py debug/b54/latest.jsonl.gz
Optional old logs: --static 100:400 --smooth 401:800 --fast 801:1000
Ranges are inclusive acquisition sequences and must come from known test segments.
All box metrics use native RGB pixels; skipped sequences and ID changes are excluded.
"""
import argparse
import gzip
import json
import math
import statistics
from collections import defaultdict

def pct(values, p):
    if not values:
        return None
    a=sorted(values)
    k=(len(a)-1)*p
    i=int(k)
    return a[i]+(a[min(i+1,len(a)-1)]-a[i])*(k-i)

def box(s):
    try:
        a=tuple(map(float,s.split(",")))
        if len(a)==4 and all(map(math.isfinite,a)) and a[2]>a[0] and a[3]>a[1]:
            return a
    except (ValueError,AttributeError):
        pass
    return None

def rows(record):
    return [(x.get("name",""),dict(x.get("values",[]))) for x in record.get("rows",[])]

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("log")
    for k in ("static","smooth","fast"):
        ap.add_argument("--"+k,action="append",default=[],metavar="FIRST:LAST")
    args=ap.parse_args()
    manual={}
    for k in ("static","smooth","fast"):
        for interval in getattr(args,k):
            lo,hi=map(int,interval.split(":"))
            if lo>hi:ap.error("invalid range")
            for seq in range(lo,hi+1):
                if seq in manual:ap.error("overlapping ranges")
                manual[seq]=k.upper()
    frames={}; labels=defaultdict(set); flow={}; stages=defaultdict(list)
    op=gzip.open if args.log.endswith(".gz") else open
    with op(args.log,"rt") as stream:
        for line in stream:
            try: rec=json.loads(line)
            except json.JSONDecodeError: continue
            rr=rows(rec)
            meta=next((v for n,v in rr if n=="b54/trace/geometry"),None)
            if meta and meta.get("sequence","").isdigit():
                seq=int(meta["sequence"])
                if seq in frames:continue
                summary=next((v for n,v in rr if n=="b53/frame"),{})
                towers={}
                for n,v in rr:
                    b=box(v.get("box"))
                    if n=="b54/trace/tower_drawn" and b and v.get("id"):
                        towers[v["id"]]=(b,v)
                frames[seq]=(rec.get("stamp_ns",0),towers)
                for k in ("stamp_to_rgb_rx_ms","rgb_rx_to_dispatch_ms","dispatch_preprocess_ms",
                          "preprocess_to_pair_done_ms","pair_done_to_geometry_ms"):
                    try: stages[k].append(float(summary[k]))
                    except (KeyError,ValueError): pass
            for n,v in rr:
                if n!="b54/trace/gui":continue
                seq=v.get("panel_task_sequence","")
                if not seq.isdigit():continue
                seq=int(seq);labels[seq].add(v.get("motion_segment","UNLABELED"))
                if v.get("flow_shown")=="true":
                    b=box(v.get("flow_box_native"))
                    try: target=int(v["flow_target_stamp_ns"])
                    except (KeyError,ValueError):continue
                    source=v.get("flow_source_sequence",str(seq))
                    if b and source.isdigit():flow.setdefault((int(source),target),b)
    label={s:manual.get(s,next(iter(labels[s])) if len(labels[s])==1 else "UNLABELED") for s in frames}
    # Do not measure across test boundaries or acquisition gaps.
    stats=defaultdict(list); jumps=defaultdict(int); coverage=defaultdict(int)
    for seq,(stamp,towers) in sorted(frames.items()):
        group=label[seq];coverage[group]+=1
        if seq-1 not in frames or label.get(seq-1)!=group:continue
        prev=frames[seq-1][1]
        for ident,(b,_) in towers.items():
            if ident not in prev:continue
            a=prev[ident][0]
            dh=abs((b[3]-b[1])-(a[3]-a[1]))
            stats[group].append(dh);jumps[group]+=dh>50
    print("Geometry frames:",len(frames),"native RGB px; adjacent sequence + same ID")
    for group in ("STATIC","SMOOTH","FAST","UNLABELED"):
        v=stats[group]
        print(group,"frames=",coverage[group],"pairs=",len(v),end=" ")
        if not v: print("NO DATA");continue
        print(f"P50={pct(v,.5):.2f}px P95={pct(v,.95):.2f}px >50px={jumps[group]}",end=" ")
        if group=="STATIC":print("target P95 <3px:", "PASS" if pct(v,.95)<3 else "FAIL")
        elif group=="SMOOTH":print("target P95 <=10px:", "PASS" if pct(v,.95)<=10 else "FAIL")
        else:print("(descriptive only, no jitter verdict)")
    # Compare flow to later full measured CAD at the exact target timestamp.
    # This is a proxy, not independent ground truth; exclude ambiguous/missing towers.
    by_stamp={stamp:(seq,towers) for seq,(stamp,towers) in frames.items()}
    err=defaultdict(list)
    for (source,target),b in flow.items():
        if source not in frames or target not in by_stamp:continue
        dst_seq,dst=by_stamp[target];src=frames[source][1]
        if len(src)!=1 or len(dst)!=1 or label[source]!=label[dst_seq]:continue
        ident=next(iter(src))
        if ident not in dst or dst[ident][1].get("metric_full_current")!="true":continue
        a=dst[ident][0]
        dx=(b[0]+b[2]-a[0]-a[2])*.5;dy=(b[1]+b[3]-a[1]-a[3])*.5
        err[label[source]].append(math.hypot(dx,dy))
    for k,v in err.items():
        print(f"{k} flow vs later measured CAD (proxy only): n={len(v)} center P95={pct(v,.95):.2f}px")
    for k,v in stages.items():
        print(f"{k}: n={len(v)} P50={pct(v,.5):.2f}ms P95={pct(v,.95):.2f}ms")
    if not stats["STATIC"] or not stats["SMOOTH"]:
        print("Missing explicit static/smooth labels: no acceptance conclusion.")
if __name__=="__main__":main()
