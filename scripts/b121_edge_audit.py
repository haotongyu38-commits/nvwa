#!/usr/bin/env python3
"""B121 read-only edge audit. Network nominal groups are proxies, not labels."""
import argparse
import collections as C
import json
from b121_size_audit import read_frames, distribution, num, vec

def fields(s):
    return dict(x.split("=",1) for x in s.split() if "=" in x)

def analyze(paths):
    sessions, frames=read_frames(paths,None,None,None)
    counts=C.defaultdict(C.Counter)
    values=C.defaultdict(list)
    frame_values=C.defaultdict(list)
    full_current=0
    timings=[]
    for seq,rows in frames:
        summary=next((v for n,v in rows if n=="b53/frame"),{})
        full_current+=summary.get("tower_display_metric_full_current")=="true"
        ms=num(summary.get("size_border_audit_ms"))
        if ms is not None:timings.append(ms)
        per=C.defaultdict(list)
        for name,r in rows:
            if not name.startswith("b53/instance/") or r.get("size_audit_mask_source")!="RAW_MASK" or r.get("inferred")=="true":
                continue
            cls=r.get("seg_class")
            labels=[{"0":"nominal350_red","1":"nominal350_blue","2":"nominal200_top"}.get(cls,"nominal_unknown")]
            if cls in ("0","1"):labels.append("nominal350_all")
            cad=r.get("cad_edge_mm")
            if cad in ("350","200"):labels.append("accepted_cad_"+cad)
            for key,v in r.items():
                if not key.startswith("size_audit_face_"):continue
                idx=key[len("size_audit_face_"):]
                if not idx.isdigit():continue
                f=fields(v);u=vec(f.get("untrimmed_mm"),2);t=vec(f.get("edges_mm"),4)
                if u is None or t is None:continue
                b=fields(r.get("size_audit_border_"+idx,""))
                status=b.get("status","NOT_RECORDED")
                old_full=(f.get("sides")==f.get("corners")=="1111" and
                          f.get("projected_inside")=="1111" and r.get("size_audit_clipped")=="false")
                full=status=="MEASURED_PROXY" and b.get("face_full_visible")=="1"
                axes=(t[0],t[1])
                metrics={"untrimmed_short_mm":min(u),"untrimmed_long_mm":max(u),
                         "trimmed_short_mm":min(axes),"trimmed_long_mm":max(axes),
                         "trim_loss_width_mm":u[0]-axes[0],"trim_loss_height_mm":u[1]-axes[1]}
                for k in ("mask_inset_pixels_p50","valid_depth_ratio_at_border"):
                    x=num(b.get(k))
                    if x is not None:metrics[k]=x
                for k in ("edge_loss_from_mask_inset_mm","edge_loss_from_depth_hole_mm",
                          "face_edge_support_ratio"):
                    for i,x in enumerate(b.get(k,"").split(",")):
                        v=num(x)
                        if v is not None:metrics[k+"_"+str(i)]=v
                for label in labels:
                    c=counts[label];c["faces"]+=1;c[status]+=1
                    c["legacy_full_proxy"]+=old_full;c["face_full_visible"]+=full
                    subsets=["all"]+(["legacy_full_proxy"] if old_full else [])+(["full_visible"] if full else [])
                    if status=="MEASURED_PROXY":subsets.append("border_measured")
                    for subset in subsets:
                        for k,v in metrics.items():
                            group="/".join((label,subset,k))
                            values[group].append(v);per[group].append(v)
        import statistics
        for k,v in per.items():frame_values[k].append(statistics.median(v))
    return {"sessions":[list(v) for v in sessions],"unique_geometry_frames":len(frames),
            "metric_full_current_frames":full_current,
            "metric_full_current_ratio_all_frames":full_current/len(frames),
            "face_counts":{k:dict(v) for k,v in sorted(counts.items())},
            "face_sample_distributions":{k:distribution(v) for k,v in sorted(values.items())},
            "frame_median_distributions":{k:distribution(v) for k,v in sorted(frame_values.items())},
            "border_audit_ms":distribution(timings),
            "limitations":"Nominal groups use network Seg labels; accepted CAD is selection-biased. Full visibility is a conservative observable proxy, not independent physical truth. Same-plane continuation outside the mask may be a neighbor. Unknown, clipped, censored and budget-skipped evidence is not zero and never certifies a face. Loss pairs are width,height; axes are not sorted. Older logs cannot establish the new full-visible predicate."}

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("logs",nargs="+");p.add_argument("--out")
    a=p.parse_args();content=json.dumps(analyze(a.logs),indent=2,ensure_ascii=False)
    if a.out:
        with open(a.out,"x",encoding="utf-8") as f:f.write(content+"\n")
    print(content)
