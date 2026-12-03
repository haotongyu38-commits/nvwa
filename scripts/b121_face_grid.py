#!/usr/bin/env python3
"""Print actual planar inlier density, residuals and independent edge spans."""
import argparse
import collections
import json
import gzip
import math

def fields(s):
    return dict(x.split("=",1) for x in s.split() if "=" in x)

def records(path):
    seen=set()
    with (gzip.open(path,"rt") if path.endswith(".gz") else open(path,encoding="utf-8")) as f:
        for line in f:
            e=json.loads(line)
            if e.get("topic")!="/br/diagnostics/b54_trace":continue
            rows=[(r["name"],dict(r["values"])) for r in e.get("rows",[])]
            meta=next((v for n,v in rows if n=="b54/trace/geometry"),None)
            if not meta:continue
            seq=meta.get("sequence")
            if seq in seen:continue
            seen.add(seq)
            for name,r in rows:
                if not name.startswith("b53/instance/"):continue
                for k,v in r.items():
                    if not k.startswith("face_occupancy_grid_"):continue
                    suffix=k[len("face_occupancy_grid_"):]
                    if not suffix.isdigit():continue
                    try:g=[int(x) for x in v.split(",")]
                    except ValueError:continue
                    if len(g)!=256 or min(g)<0:continue
                    yield seq,name,suffix,r,g

def render(g):
    symbols=" .:-=+*#%@"
    mx=max(g)
    return "\n".join("".join(symbols[min(9,1+int(8*math.log1p(n)/math.log1p(mx)))] if n and mx else " " for n in g[y*16:(y+1)*16]) for y in range(16))

def metrics(g):
    # A sparsely sampled rectangular surface may also have empty cells.
    # Report density descriptors, never infer an L-shaped object label.
    rows=[sum(n>0 for n in g[y*16:(y+1)*16]) for y in range(16)]
    cols=[sum(g[y*16+x]>0 for y in range(16)) for x in range(16)]
    return {"occupied_fraction":sum(rows)/256,"row_occupancy":rows,"column_occupancy":cols}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("log");p.add_argument("--class-id",choices=["0","1","2"])
    p.add_argument("--sequence");p.add_argument("--limit",type=int,default=8)
    p.add_argument("--out",help="JSONL of ALL matching faces, independent of print limit")
    a=p.parse_args();counts=collections.Counter();printed=0
    out=open(a.out,"x",encoding="utf-8") if a.out else None
    try:
        for seq,name,idx,r,g in records(a.log):
            if a.class_id is not None and r.get("seg_class")!=a.class_id:continue
            if a.sequence is not None and seq!=a.sequence:continue
            counts[r.get("seg_class","unknown")]+=1
            item={"sequence":seq,"instance":name,"face":idx,"seg_class":r.get("seg_class"),
                "grid":g,"meta":fields(r.get("face_occupancy_meta_"+idx,"")),
                "outline":fields(r.get("size_audit_face_"+idx,"")),
                "border":fields(r.get("size_audit_border_"+idx,"")),
                "edge_observed_spans_mm":r.get("face_edge_len_mm_"+idx),
                "edge_inlier_coverage":r.get("face_edge_inlier_support_ratio_"+idx),
                "edge_longest_run":r.get("face_edge_inlier_longest_run_ratio_"+idx),
                "residual_grid_mm":r.get("face_residual_grid_mm_"+idx),**metrics(g)}
            if out:out.write(json.dumps(item,ensure_ascii=False)+"\n")
            if printed<max(0,a.limit):
                print("seq",seq,name,"face",idx,"class",item["seg_class"],item["meta"])
                print(render(g));print("spans mm:",item["edge_observed_spans_mm"],
                    "coverage:",item["edge_inlier_coverage"],"run:",item["edge_longest_run"])
                print("outline:",item["outline"],"border:",item["border"]);print()
                printed+=1
        print("face counts by network class:",dict(counts))
        if not counts:print("No occupancy records: check branch, diagnostic flag and selection.")
    finally:
        if out:out.close()
if __name__=="__main__":main()
