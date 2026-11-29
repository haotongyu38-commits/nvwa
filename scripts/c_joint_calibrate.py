#!/usr/bin/env python3
"""Fit T_body_optical from independently measured matched 3D landmarks.
Input coordinates MUST already be in Point-LIO IMU body and D455 optical, metres.
Never use a moving target or the fit itself to create body-frame ground truth.
"""
import argparse, hashlib, json
from pathlib import Path
import numpy as np
import yaml

def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()
def load_points(rows):
    a=np.asarray([x["optical_m"] for x in rows],dtype=float)
    b=np.asarray([x["body_m"] for x in rows],dtype=float)
    if a.shape!=(len(rows),3) or b.shape!=a.shape or not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError("invalid correspondences")
    return a,b
def fit(rows):
    if len(rows)<8 or len({x["capture_id"] for x in rows})<3: raise ValueError("need >=8 landmarks in >=3 captures")
    a,b=load_points(rows)
    ac=a-a.mean(0);bc=b-b.mean(0)
    for x in (ac,bc):
        v=np.linalg.svd(x,compute_uv=False)
        if v[0]<.1 or v[-1]/v[0]<.05: raise ValueError("degenerate landmark arrangement; use several ranges/tilted planes")
    u,_,vt=np.linalg.svd(ac.T@bc)
    r=vt.T@u.T
    if np.linalg.det(r)<0: vt[-1]*=-1;r=vt.T@u.T
    t=b.mean(0)-r@a.mean(0)
    return r,t
def residual(rows,r,t):
    a,b=load_points(rows);e=np.linalg.norm(a@r.T+t-b,axis=1)
    return dict(count=len(e),rms_m=float(np.sqrt(np.mean(e**2))),p95_m=float(np.percentile(e,95)),max_m=float(e.max()))
def quaternion(r):
    # Stable largest-eigenvector conversion; verify active rotation via reconstruction.
    from c_joint_fusion_core import rotate
    # use a standard symmetric eigenproblem with xyzw order
    k=np.array([[r[0,0]-r[1,1]-r[2,2],r[0,1]+r[1,0],r[0,2]+r[2,0],r[2,1]-r[1,2]],
        [r[0,1]+r[1,0],r[1,1]-r[0,0]-r[2,2],r[1,2]+r[2,1],r[0,2]-r[2,0]],
        [r[0,2]+r[2,0],r[1,2]+r[2,1],r[2,2]-r[0,0]-r[1,1],r[1,0]-r[0,1]],
        [r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1],r.trace()]])/3
    _,v=np.linalg.eigh(k);q=v[:,-1]
    if q[3]<0:q=-q
    if not np.allclose(np.column_stack([rotate(q,e) for e in np.eye(3)]),r,atol=1e-7):raise ValueError("quaternion convention failure")
    return q.tolist()
def solve(data):
    a,b=data["fit"],data["holdout"]
    if len(b)<6 or len({x["capture_id"] for x in b})<2: raise ValueError("need >=6 independent landmarks in >=2 held-out captures")
    if {x["capture_id"] for x in a}&{x["capture_id"] for x in b}: raise ValueError("fit/holdout capture leakage")
    r,t=fit(a)
    if np.linalg.norm(t)<1e-5 and np.linalg.norm(r-np.eye(3))<1e-5: raise ValueError("identity transform cannot represent independent sensors")
    return dict(translation_m=t.tolist(),quaternion_xyzw=quaternion(r),fit=residual(a,r,t),holdout=residual(b,r,t))
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("points",type=Path);p.add_argument("--out",type=Path,required=True)
    a=p.parse_args()
    data=yaml.safe_load(a.points.read_text()); result=solve(data)
    report=dict(result,source_sha256=sha(a.points),source_file=str(a.points.resolve()),physical_accuracy="NOT_RUN",certification="REVIEW_REQUIRED",device_identity=data.get("device_identity"),optical_frame=data.get("optical_frame"),measurement_method=data.get("measurement_method"))
    with a.out.open("x") as f: json.dump(report,f,indent=2,allow_nan=False)
    print(json.dumps(report,indent=2))
if __name__=="__main__":main()
