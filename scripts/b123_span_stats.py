#!/usr/bin/env python3
"""Compare paired depth and RGB-plane spans on one real recording."""
import argparse
import collections
import gzip
import json
import math
import statistics

def num(row,k):
    try:
        v=float(row[k])
        return v if math.isfinite(v) and v>=0 else None
    except (KeyError,TypeError,ValueError):
        return None

def dist(xs):
    xs=sorted(xs)
    if not xs:return {"n":0,"p50":None,"p95":None}
    def q(p):
        i=(len(xs)-1)*p;a=int(i)
        return xs[a]+(xs[min(a+1,len(xs)-1)]-xs[a])*(i-a)
    return {"n":len(xs),"p50":q(.5),"p95":q(.95)}

def load(path):
    rows={};frames=set()
    op=gzip.open if path.endswith(".gz") else open
    with op(path,"rt",encoding="utf-8") as f:
        for line in f:
            e=json.loads(line)
            if e.get("topic")!="/br/diagnostics/b54_trace":continue
            for x in e.get("rows",[]):
                if not x["name"].startswith("b123/shadow/instance/"):continue
                r=dict(x["values"])
                if "b123_span_valid" not in r:continue
                key=(r.get("sequence"),x["name"])
                rows.setdefault(key,r);frames.add(key[0])
    return list(rows.values()),len(frames)

def group(rows,nominal):
    good=[r for r in rows if r.get("b123_span_valid")=="true"]
    out={"instances":len(rows),"valid":len(good),"valid_rate":len(good)/len(rows) if rows else None,
         "reasons":dict(collections.Counter(r.get("b123_span_reason","UNKNOWN") for r in rows)),
         "paired":{}}
    for axis in ("u","v","short","long"):
        pairs=[]
        for r in good:
            d=[num(r,"b123_span_depth_mm_"+k) for k in ("u","v")]
            rgb=[num(r,"b123_span_rgb_mm_"+k) for k in ("u","v")]
            if any(x is None for x in d+rgb):continue
            # Short/long are selected by the DEPTH axis ordering, not
            # independently sorted measurements; retain paired direction.
            i=0 if axis=="u" else 1 if axis=="v" else int(d[1]<d[0]) if axis=="short" else int(d[1]>=d[0])
            pairs.append((d[i],rgb[i]))
        a=[x for x,y in pairs];b=[y for x,y in pairs]
        ea=[abs(x-nominal) for x in a];eb=[abs(y-nominal) for y in b]
        out["paired"][axis]={"depth_mm":dist(a),"rgb_plane_mm":dist(b),
            "depth_abs_error_vs_nominal_mm":dist(ea),"rgb_abs_error_vs_nominal_mm":dist(eb),
            "depth_signed_error_mm":dist([x-nominal for x in a]),
            "rgb_signed_error_mm":dist([x-nominal for x in b]),
            "improvement_abs_error_mm":dist([x-y for x,y in zip(ea,eb)]),
            "rgb_closer_count":sum(y<x for x,y in zip(ea,eb))}
    out["depth_spans_all_available"]={k:dist([v for r in rows if (v:=num(r,"b123_span_depth_mm_"+k)) is not None]) for k in ("u","v")}
    return out

def summarize(rows,frames):
    return {"unique_frames_with_instances":frames,"instances":len(rows),
        "seg_class_is_not_ground_truth":True,
        "all_reasons":dict(collections.Counter(r.get("b123_span_reason","UNKNOWN") for r in rows)),
        "solve_ms":dist([v for r in rows if (v:=num(r,"b123_span_ms")) is not None]),
        "by_seg_nominal_mm":{str(e):group([r for r in rows if num(r,"b123_span_seg_nominal_mm")==e],e) for e in (200,350)}}

def self_test():
    r={"b123_span_valid":"true","b123_span_reason":"OK","b123_span_seg_nominal_mm":"350",
       "b123_span_depth_mm_u":"350","b123_span_depth_mm_v":"338",
       "b123_span_rgb_mm_u":"349","b123_span_rgb_mm_v":"350","b123_span_ms":"0.5"}
    s=summarize([r],1)["by_seg_nominal_mm"]["350"]["paired"]
    assert s["short"]["improvement_abs_error_mm"]["p50"]==12
    assert s["long"]["improvement_abs_error_mm"]["p50"]==-1
    assert s["short"]["rgb_plane_mm"]["p50"]==350
    print("PASS paired span statistics fixture (not physical data)")

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("log",nargs="?");p.add_argument("--self-test",action="store_true")
    a=p.parse_args()
    if a.self_test:self_test()
    elif a.log:
        rows,frames=load(a.log)
        if not rows:p.error("No span audit records; enable B123_SHADOW=1 B123_EDGE_SHADOW=1")
        print(json.dumps(summarize(rows,frames),indent=2,ensure_ascii=False,allow_nan=False))
    else:p.error("provide log or --self-test")
