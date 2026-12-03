#!/usr/bin/env python3
"""B121 density-separated raw size, raw mask, and nominal recovery audit."""
import argparse
import collections as C
import json
import statistics
from b121_size_audit import read_frames, distribution, num, vec
from b121_face_grid import fields

def analyze(paths):
    sessions, frames=read_frames(paths,None,None,None)
    face_counts=C.Counter(); fail_counts=C.Counter(); model_counts=C.Counter()
    mask_counts=C.Counter(); metrics=C.defaultdict(list); frame_metrics=C.defaultdict(list)
    for seq,rows in frames:
        per=C.defaultdict(list)
        for name,r in rows:
            if name.startswith("b121/raw_mask/"):
                idx=name.rsplit("/",1)[1]; group="mask/class_"+r.get("seg_class","unknown")
                mask_counts[group+"/"+r.get("status","MISSING")]+=1
                for k in ("pixel_count","area_ratio","components"):
                    v=num(r.get("seg_mask_"+k+"_"+idx))
                    if v is not None:per[group+"/"+k].append(v)
                hist=r.get("seg_mask_color_hist_"+idx,"")
                try:
                    h={k:int(v) for k,v in (x.split("=") for x in hist.split(","))}
                    total=sum(h.values())
                    if total:
                        for k,v in h.items():per[group+"/"+k+"_ratio"].append(v/total)
                except (ValueError,TypeError):pass
                continue
            if not name.startswith("b53/instance/"):continue
            cls=r.get("seg_class","unknown"); label="class_"+cls
            for k in ("b121_nominal_face_350","b121_nominal_face_200","b121_nominal_face_accepted"):
                if k in r:model_counts[label+"/"+k+"/"+r[k]]+=1
            if r.get("b121_nominal_face_accepted")=="true":
                for k in ("b121_nominal_surface_rms_mm","b121_nominal_all_surface_rms_mm","b121_nominal_model_edge_mm"):
                    v=num(r.get(k))
                    if v is not None:per[label+"/model/"+k].append(v)
            if r.get("size_audit_mask_source")!="RAW_MASK" or r.get("inferred")=="true":continue
            for k,v in r.items():
                if k.startswith("face_full_fail_reason_"):
                    for reason in set(v.split("|")):
                        fail_counts[label+"/"+reason.split(":")[0]]+=1
                if not k.startswith("face_occupancy_grid_"):continue
                idx=k[len("face_occupancy_grid_"):]
                if not idx.isdigit():continue
                try:grid=[int(x) for x in v.split(",")]
                except ValueError:continue
                if len(grid)!=256 or min(grid)<0:continue
                meta=fields(r.get("face_occupancy_meta_"+idx,""))
                count=num(meta.get("inliers"))
                if count is None:continue
                occupancy=sum(x>0 for x in grid)/256
                group="dense" if count>=800 and occupancy>=.70 else "sparse" if count<=335 or occupancy<.45 else "intermediate"
                f=fields(r.get("size_audit_face_"+idx,""))
                border=fields(r.get("size_audit_border_"+idx,""))
                u=vec(f.get("untrimmed_mm"),2)
                base=label+"/"+group
                face_counts[base+"/faces"]+=1
                full=border.get("status")=="MEASURED_PROXY" and border.get("face_full_visible")=="1"
                face_counts[base+"/full_visible"]+=full
                subsets=[base]
                if f.get("sides")==f.get("corners")=="1111" and r.get("size_audit_clipped")=="false":
                    subsets.append(base+"/legacy_full_proxy")
                if full:subsets.append(base+"/full_visible")
                for prefix in subsets:
                    per[prefix+"/inliers"].append(count);per[prefix+"/occupied_fraction"].append(occupancy)
                    if u and min(u)>0:
                        per[prefix+"/short_mm"].append(min(u))
                        per[prefix+"/long_mm"].append(max(u))
                        per[prefix+"/short_long_ratio"].append(min(u)/max(u))
                    z=num(border.get("valid_depth_ratio_at_border"))
                    if z is not None:per[prefix+"/valid_border_ratio"].append(z)
        for k,v in per.items():
            metrics[k].extend(v);frame_metrics[k].append(statistics.median(v))
    return {"sessions":[list(x) for x in sessions],"frames":len(frames),
        "face_counts":dict(face_counts),"full_fail_reasons":dict(fail_counts),
        "model_decisions":dict(model_counts),"mask_status":dict(mask_counts),
        "distributions":{k:distribution(v) for k,v in sorted(metrics.items())},
        "frame_median_distributions":{k:distribution(v) for k,v in sorted(frame_metrics.items())},
        "limitations":"Density thresholds are diagnostic strata, not proof of visibility or production gates. Raw mask colors/components are not proof of incomplete object. Failure reasons are nonexclusive; counts do not sum to face total. Missing or skipped audits are not zero. Fixed CAD size is separate from observed extent."}

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("logs",nargs="+");p.add_argument("--out")
    a=p.parse_args();result=json.dumps(analyze(a.logs),ensure_ascii=False,indent=2)
    if a.out:
        with open(a.out,"x",encoding="utf-8") as f:f.write(result+"\n")
    print(result)
