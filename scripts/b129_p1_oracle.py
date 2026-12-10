#!/usr/bin/env python3
"""P1 offline fixed-size, gravity-aligned cuboid search. No FaceOutline.
Requires numpy and opencv-python (or system cv2). No ROS, GPU or training.
Finite search is not a proof of impossibility. No output is certified CAD.
"""
import argparse
import gzip
import itertools
import json
import math
import pathlib
from collections import Counter
import numpy as np
import cv2

CORNERS = np.array(list(itertools.product((-1., 1.), repeat=3)))
def band(z):
    return float(np.clip(.0032*z*z, .006, .024))

def basis(up, yaw):
    u = np.asarray(up, float)
    u /= np.linalg.norm(u)
    # Use the least aligned optical axis as reference.
    ref = np.eye(3)[np.argmin(np.abs(u))]
    x = ref-u*np.dot(ref,u)
    x /= np.linalg.norm(x)
    y = np.cross(u,x)
    a = np.deg2rad(yaw)
    return np.column_stack((np.cos(a)*x+np.sin(a)*y,
                            -np.sin(a)*x+np.cos(a)*y,u))

def axis_centers(v, half, b):
    lo, hi = np.quantile(v, [.02,.98])
    # Both support boundaries may be observed cube faces. Include centers
    # BEHIND the observed surface, not just inside the patch's AABB.
    if hi-lo > 2*half:
        k = min(7, max(3, int(np.ceil((hi-lo-2*half)/max(.025,half*.45)))+1))
        inside = np.linspace(lo+half, hi-half, k)
    else:
        inside = np.linspace(hi-half,lo+half,3)
    vals = np.r_[inside, lo-half, hi+half, (lo+hi)*.5]
    return np.unique(np.round(vals, 6))

def search(patch, up, edges, keep=18):
    """Return geometric max and diverse shortlist, per size. No image quad."""
    b = band(np.median(patch[:,2]))
    peak = 0.
    best = []
    tested = 0
    for e in edges:
        h=e*.5
        heap=[]
        # Include normal-derived orientation for a real planar patch,
        # independently of any rectangular outline.
        A0=basis(up,0.)
        _,_,vh=np.linalg.svd(patch-patch.mean(axis=0),full_matrices=False)
        normal=vh[-1]@A0
        yaws=list(range(0,90,5))
        if np.linalg.norm(normal[:2])>.5:
            yaws.append(float(np.degrees(np.arctan2(normal[1],normal[0]))%90))
        for yaw in sorted(set(yaws)):
            A=basis(up,yaw)
            p=patch@A
            centers=np.array(list(itertools.product(*(axis_centers(p[:,j],h,b) for j in range(3)))))
            tested += len(centers)
            # Batch to cap working memory. Extent is a box surface distance
            # in L-infinity, not a distance to six infinite planes.
            local_best=[]
            for i in range(0,len(centers),64):
                c=centers[i:i+64]
                delta=p[None,:,:]-c[:,None,:]
                extent=np.max(np.abs(delta),axis=2)
                hits=np.sum(np.abs(extent-h)<=b,axis=1)
                inside=np.sum(extent<h-.5*b,axis=1)
                peak=max(peak,float(hits.max()/len(patch)))
                # A camera-facing surface gets priority over the equally
                # good mathematical fit on the hidden side of a cube.
                facing=np.any((np.abs(np.abs(delta)-h)<=b)&
                              (delta*p[None,:,:]<0),axis=2)
                visible=np.sum(facing&(np.abs(extent-h)<=b),axis=1)
                score=visible-2.*inside
                order=np.argsort(-score,kind="stable")[:12]
                for j in order:
                    if visible[j]<20:
                        continue
                    local_best.append((float(score[j]),float(hits[j]/len(patch)),
                                       c[j]@A.T,A,e,float(yaw)))
            # Preserve spatially distinct modes, not 18 copies of one pose.
            local_best.sort(key=lambda x:-x[0])
            distinct=[]
            for x in local_best:
                if all(np.linalg.norm(x[2]-y[2])>=.035 for y in distinct):
                    distinct.append(x)
                if len(distinct)>=5:
                    break
            heap.extend(distinct)
        heap.sort(key=lambda x:-x[0])
        distinct=[]
        for x in heap:
            if all(np.linalg.norm(x[2]-y[2])>=.025 or
                   min(abs(x[5]-y[5]),90-abs(x[5]-y[5]))>=10 for y in distinct):
                distinct.append(x)
            if len(distinct)>=keep:
                break
        best.extend(distinct)
    return peak,best,tested

def ray_metrics(cloud,c,A,e):
    h=e*.5; b=band(c[2])
    p=(cloud-c)@A
    extent=np.max(np.abs(p),axis=1)
    inside=extent<h-.5*b
    origin=-c@A
    ray=(cloud/cloud[:,2,None])@A
    parallel=np.abs(ray)<1e-10
    safe=np.where(parallel,1.,ray)
    l=(-h-origin)/safe
    r=(h-origin)/safe
    lo=np.minimum(l,r); hi=np.maximum(l,r)
    lo=np.where(parallel,-np.inf,lo)
    hi=np.where(parallel,np.inf,hi)
    enter=np.maximum(0.,lo.max(axis=1)); leave=hi.min(axis=1)
    hit=(enter<=leave)&(enter>.15)&~np.any(parallel&(np.abs(origin)>h),axis=1)
    tolerance=max(.020,2*b)
    support=hit&(np.abs(cloud[:,2]-enter)<=tolerance)&(np.abs(extent-h)<=b)
    free=hit&(cloud[:,2]>enter+tolerance)
    n=int(support.sum()); f=int(inside.sum()); g=int(free.sum())
    # A meaningful observed face must have area, not merely a line or a
    # cluster. A single visible face is permitted, not called measured 6DoF.
    spread=False
    face_count=0
    for axis in range(3):
        dims=[i for i in range(3) if i!=axis]
        for sign in (-1,1):
            on=support&(np.abs(sign*p[:,axis]-h)<=b)
            if on.sum()<12:
                continue
            uv=p[on][:,dims]
            widths=np.quantile(uv,.95,axis=0)-np.quantile(uv,.05,axis=0)
            bins=np.clip(np.floor((uv/e+.5)*4).astype(int),0,3)
            occupied=len(np.unique(bins,axis=0))
            if min(widths)>=.35*e and occupied>=6:
                spread=True;face_count+=1
    passed=(n>=20 and f<=.05*len(cloud) and f<=.05*(n+f)
            and g<=.10*(n+g) and spread)
    return support,dict(supported=n,foreign=f,free_space=g,face_count=face_count,
                        cloud_pass=bool(passed))

def decode_runs(s,shape):
    out=np.zeros(shape,np.uint8)
    for row in s.split(";"):
        if row:
            y,a,b=map(int,row.split(","))
            if not (0<=y<shape[0] and 0<=a<b<=shape[1]):
                raise ValueError("bad mask run")
            out[y,a:b]=1
    return out

def image_metrics(c,A,e,K,D,scale,mask,material):
    xyz=CORNERS*(e*.5)@A.T+c
    if np.min(xyz[:,2])<=.15:
        return None
    uv=cv2.projectPoints(xyz,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1,2)*scale
    if not np.isfinite(uv).all() or np.any(uv<3) or np.any(uv>=np.array(mask.shape[::-1])-3):
        return None
    hull=cv2.convexHull(np.rint(uv).astype(np.int32))
    sil=np.zeros_like(mask)
    cv2.fillConvexPoly(sil,hull,1)
    area=int(sil.sum()); inter=int((sil&mask).sum())
    if area<100:
        return None
    return sil,dict(mask_precision=inter/area,
                    parent_iou=inter/max(1,area+int(mask.sum())-inter),
                    material_precision=int((sil&mask&material).sum())/area)

def overlaps(a,b):
    ca,A,e=a["center"],a["axes"],a["edge"]
    cb,B,f=b["center"],b["axes"],b["edge"]
    axes=[*A.T,*B.T,*[np.cross(x,y) for x in A.T for y in B.T]]
    for v in axes:
        norm=np.linalg.norm(v)
        if norm<1e-8:
            continue
        v=v/norm
        r=e*.5*np.abs(A.T@v).sum()+f*.5*np.abs(B.T@v).sum()
        if abs((cb-ca)@v)>=r-.006:
            return False
    return True

def solve(cloud, sets, up, K,D,scale,mask,material,allow_top):
    edges=(.20,.35) if allow_top else (.35,)
    results=[]; candidates=[]
    # Whole parent ROI is an additional proposal source: complementary
    # visible faces can support a cube even if no individual patch does.
    # Do not include it in the 149-patch denominator.
    parent_stats=None
    for kind,ids in [*sets,("whole_roi",np.arange(len(cloud)))]:
        patch=cloud[ids]
        peak,shortlist,tested=search(patch,up,edges)
        stats=dict(kind=kind,points=len(ids),tested=tested,geometric_best=peak,
                   geometric85=peak>=.85,visible85=False,cloud85=False,validated85=False,partial_valid=False,
                   best_visible=0.,best_parent_iou=0.,cloud_passes=0,image_passes=0)
        for score,fraction,c,A,e,yaw in shortlist:
            support,metrics=ray_metrics(cloud,c,A,e)
            visible=float(support[ids].mean())
            stats["best_visible"]=max(stats["best_visible"],visible)
            stats["visible85"]|=visible>=.85
            if not metrics["cloud_pass"]:
                continue
            stats["cloud_passes"]+=1
            stats["cloud85"]|=visible>=.85
            image=image_metrics(c,A,e,K,D,scale,mask,material)
            if image is None:
                continue
            sil,im=image
            if im["mask_precision"]<.85 or im["material_precision"]<.65:
                continue
            stats["image_passes"]+=1
            stats["best_parent_iou"]=max(stats["best_parent_iou"],im["parent_iou"])
            # Patch must actually contribute observed support; no unrelated
            # cube found by chance can count as its recovery.
            if support[ids].sum()<20:
                continue
            stats["partial_valid"]=True
            stats["validated85"]|=visible>=.85
            candidates.append(dict(center=c,axes=A,edge=e,yaw=yaw,support=support,
                                   silhouette=sil,patch_fraction=visible,**metrics,**im))
        if kind=="whole_roi":
            parent_stats=stats
        else:
            results.append(stats)
    # Offline multi-instance union. Keep only non-overlapping cubes which
    # add current measured points; rank by new explained points, not count.
    remaining=candidates[:]; chosen=[]; covered=np.zeros(len(cloud),bool)
    union=np.zeros_like(mask)
    while remaining and len(chosen)<4:
        eligible=[x for x in remaining if not any(overlaps(x,y) for y in chosen)]
        if not eligible:
            break
        x=max(eligible,key=lambda q:(int((q["support"]&~covered).sum()),
                                   q["mask_precision"],q["patch_fraction"]))
        if (x["support"]&~covered).sum()<20:
            break
        chosen.append(x);covered|=x["support"];union|=x["silhouette"]
        remaining=[q for q in remaining if q is not x]
    inter=int((union&mask).sum())
    union_iou=inter/max(1,int((union|mask).sum()))
    # Keep ambiguity explicit: different non-symmetric poses with almost
    # identical support are not uniquely determined by this search.
    packed=[]
    for x in chosen:
        n=x["supported"]
        competitors=sum(
            y is not x and abs(y["supported"]-n)<=max(3,.05*n)
            and (np.linalg.norm(y["center"]-x["center"])>.035 or abs(y["edge"]-x["edge"])>.01
                 or min(abs(y["yaw"]-x["yaw"]),90-abs(y["yaw"]-x["yaw"]))>10)
            and (y["support"]&x["support"]).sum()>=.80*max(1,min(n,y["supported"]))
            for y in candidates)
        packed.append({k:(v.tolist() if isinstance(v,np.ndarray) else v)
                       for k,v in x.items() if k not in ("support","silhouette")}|{"alternatives":competitors})
    return dict(patches=results,parent_search=parent_stats,candidates=packed,valid_proposals=len(candidates),
                union_iou=union_iou,union_supported=float(covered.mean()),
                union_mask_precision=inter/max(1,int(union.sum())))

def parse_row(v):
    def nums(key):
        return np.fromstring(v["b129_oracle_"+key].rstrip(","),sep=",")
    samples=np.array([list(map(float,s.split(","))) for s in v["b129_oracle_samples"].split(";") if s])
    if samples.ndim!=2 or samples.shape[1]!=5 or not np.isfinite(samples).all():
        raise ValueError("invalid samples")
    cloud=samples[:,2:]
    if np.any(cloud[:,2]<=.15):
        raise ValueError("invalid depth")
    sets=[]
    for text in v["b129_oracle_sets"].split(";"):
        if not text:
            continue
        kind,idx=text.split(":")
        ids=np.fromstring(idx.rstrip(","),sep=",",dtype=int)
        if len(ids)<80 or np.any(ids<0) or np.any(ids>=len(cloud)) or len(np.unique(ids))!=len(ids):
            raise ValueError("invalid patch indices")
        sets.append((kind,ids))
    if len(sets)!=int(v["b129_roi_local_fits"]):
        raise ValueError("patch count mismatch")
    w,h,sx,sy=nums("image")
    shape=(int(h),int(w))
    up=nums("up")
    if up.size!=3 or not np.isfinite(up).all() or np.linalg.norm(up)<.5:
        raise ValueError("missing gravity assumption")
    return cloud,sets,up,nums("K").reshape(3,3),nums("D"),np.array([sx,sy]),decode_runs(v["b129_oracle_mask"],shape),decode_runs(v["b129_oracle_material"],shape),v["b129_oracle_allow_top"]=="true"

def self_test():
    # A full square on the optical-facing plane, no rear observations.
    # Its physical center lies outside the observed patch depth range.
    K=np.array([[800.,0,320],[0,800,240],[0,0,1.]])
    D=np.zeros(5); scale=np.ones(2); up=np.array([0.,-1.,0.])
    cloud=np.array([[x,y,2.] for x in np.linspace(-.17,.17,18) for y in np.linspace(-.17,.17,18)])
    mask=np.zeros((480,640),np.uint8)
    cv2.rectangle(mask,(250,170),(390,310),1,-1)
    out=solve(cloud,[("plane",np.arange(len(cloud)))],up,K,D,scale,mask,mask,False)
    assert out["patches"][0]["geometric85"],out
    assert out["patches"][0]["validated85"],out
    assert out["candidates"],out
    # A rear-facing mathematical fit in front of the observed points
    # must fail the free-space test.
    _,bad=ray_metrics(cloud,np.array([0.,0.,1.825]),np.eye(3),.35)
    assert not bad["cloud_pass"],bad
    print("P1 self-test PASS")

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run",nargs="?",type=pathlib.Path)
    ap.add_argument("--self-test",action="store_true")
    ap.add_argument("--baseline",type=pathlib.Path,help="B0 run dir; compare exact frame/instance capture keys and local-fit counts")
    args=ap.parse_args()
    if args.self_test:
        self_test()
    if args.run is None:
        if args.self_test:
            return
        ap.error("run directory required")
    root=args.run
    run=json.loads((root/"run.json").read_text())
    if not run.get("complete") or run.get("effective_experiment_env",{}).get("B129_ORACLE_EXPORT")!="1":
        ap.error("run must be complete and captured with B129_ORACLE_EXPORT=1")
    rows=[];counts=Counter();errors=[];capture_keys={}
    with gzip.open(root/"geometry.jsonl.gz","rt") as stream:
        for line in stream:
            frame=json.loads(line);counts["frames"]+=1
            for s in frame["status"]:
                if not s["name"].startswith("b53/instance/"):
                    continue
                v=s["values"]
                if "b129_roi_local_fits" not in v:
                    continue
                counts["expected_sets"]+=int(v["b129_roi_local_fits"])
                capture_keys[(str(frame["frame_id"]),s["name"])]=int(v["b129_roi_local_fits"])
                try:
                    out=solve(*parse_row(v))
                except (KeyError,ValueError,cv2.error) as exc:
                    errors.append([frame["frame_id"],s["name"],str(exc)])
                    continue
                counts["rois"]+=1
                for p in out["patches"]:
                    counts["sets"]+=1
                    for k in ("geometric85","visible85","cloud85","validated85","partial_valid","tested"):
                        counts[k]+=int(p[k])
                counts["retained"]+=len(out["candidates"])
                counts["unambiguous_retained"]+=sum(x["alternatives"]==0 for x in out["candidates"])
                counts["rois_with_candidates"]+=bool(out["candidates"])
                counts["single_parent_iou80"]+=sum(x["parent_iou"]>=.80 for x in out["candidates"])
                counts["union_iou80"]+=out["union_iou"]>=.80
                rows.append(dict(frame=frame["frame_id"],instance=s["name"],**out))
                print(f'ROI {counts["rois"]}: sets={len(out["patches"])} candidates={len(out["candidates"])}',flush=True)
    if counts["frames"]!=176 or not counts["sets"] or counts["sets"]!=counts["expected_sets"]:
        errors.append(["incomplete capture",dict(counts)])
    baseline_compare=None
    if args.baseline:
        old=json.loads((args.baseline/"run.json").read_text())
        for key in ("dataset_sha256","config_sha256","engine_sha256"):
            if old.get(key)!=run.get(key):
                errors.append(["baseline provenance mismatch",key])
        baseline={}
        with gzip.open(args.baseline/"geometry.jsonl.gz","rt") as stream:
            for line in stream:
                f=json.loads(line)
                for s in f["status"]:
                    if s["name"].startswith("b53/instance/") and "b129_roi_local_fits" in s["values"]:
                        baseline[(str(f["frame_id"]),s["name"])]=int(s["values"]["b129_roi_local_fits"])
        baseline_compare=dict(original_rois=len(baseline),original_sets=sum(baseline.values()),
            identical_roi_fit_counts=sum(capture_keys.get(k)==v for k,v in baseline.items()),
            missing=[list(k) for k in sorted(baseline.keys()-capture_keys.keys())],
            added=[list(k) for k in sorted(capture_keys.keys()-baseline.keys())],
            changed=[list(k) for k in sorted(baseline.keys()&capture_keys.keys()) if baseline[k]!=capture_keys[k]])
    rates={k:counts[k]/max(1,counts["sets"]) for k in ("geometric85","visible85","cloud85","validated85","partial_valid")}
    report=dict(errors=errors,counts=dict(counts),rates=rates,rows=rows,baseline_compare=baseline_compare,
                caveat="Finite gravity-aligned search; no ground truth, no certified CAD. Parent IoU is not individual object IoU.")
    report["pass"]=not errors
    report["capture_commit"]=run.get("commit")
    report["dataset_sha256"]=run.get("dataset_sha256")
    report["interpretation"]=("prioritize P1 if validated85 or credible multi-cell union demonstrates support; "
        "low rates under finite sampling are not proof of geometric impossibility; inspect ambiguous and clipped cases")
    def _jsonable(o):
        if hasattr(o,"item"): return o.item()
        if hasattr(o,"tolist"): return o.tolist()
        return str(o)
    (root/"p1_oracle.json").write_text(
        json.dumps(report,indent=2,allow_nan=False,default=_jsonable)+"\n")
    print(json.dumps({k:v for k,v in report.items() if k!="rows"},indent=2))
    if errors:
        raise SystemExit(1)
if __name__=="__main__":
    main()
