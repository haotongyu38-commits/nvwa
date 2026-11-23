"""Field geometry residuals and observability tests for map->odom correction.

Do not convert partial observations of ramps, steps or cylinders to arbitrary
six-degree-of-freedom poses.
"""
from __future__ import annotations
import numpy as np

def signed_plane_distance(point,plane):
    p=np.asarray(point,float); q=np.asarray(plane,float)
    if p.shape!=(3,) or q.shape!=(4,):raise ValueError("shapes")
    n=q[:3]; length=np.linalg.norm(n)
    if length<1e-10:raise ValueError("zero normal")
    return float((n@p+q[3])/length)

def observability(J, min_rank=3, tol=1e-6):
    A=np.asarray(J,float)
    if A.ndim!=2 or not np.all(np.isfinite(A)):raise ValueError("jacobian")
    singular=np.linalg.svd(A,compute_uv=False)
    rank=int((singular>tol).sum())
    return {"rank":rank,"sufficient":rank>=min_rank,"singular_values":singular}

def match_plane_normals(n1,n2,max_angle_deg=12):
    a=np.asarray(n1,float);b=np.asarray(n2,float)
    if a.shape!=(3,) or b.shape!=(3,):raise ValueError("shape")
    if np.linalg.norm(a)<1e-9 or np.linalg.norm(b)<1e-9:return False
    cos=float(np.clip(np.abs(a@b)/(np.linalg.norm(a)*np.linalg.norm(b)),-1,1))
    return bool(np.degrees(np.arccos(cos))<=max_angle_deg)
