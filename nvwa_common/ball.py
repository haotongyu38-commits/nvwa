"""Known-radius ball center fit from a segmented depth point cloud.

A sparse or small-arc observation is ambiguous; downstream must check residual,
coverage and condition number before using the result as a grasp target.
"""
from __future__ import annotations
import numpy as np

def fit_ball_center(points, radius_m, initial=None, max_iterations=20):
    p=np.asarray(points,float)
    if p.ndim!=2 or p.shape[1]!=3 or len(p)<8:
        raise ValueError("need Nx3 with N>=8")
    if radius_m<=0 or not np.all(np.isfinite(p)):
        raise ValueError("radius or points")
    center=(p.mean(axis=0) if initial is None else np.asarray(initial,float)).copy()
    if center.shape!=(3,):raise ValueError("initial center")
    for _ in range(max_iterations):
        delta=center[None,:]-p
        d=np.linalg.norm(delta,axis=1)
        valid=d>1e-8
        if valid.sum()<8:break
        residual=d[valid]-radius_m
        J=delta[valid]/d[valid,None]
        w=np.minimum(1.,.015/np.maximum(1e-12,np.abs(residual)))
        h=J.T@(w[:,None]*J)+1e-6*np.eye(3)
        grad=J.T@(w*residual)
        step=np.linalg.solve(h,grad)
        center-=np.clip(step,-.1,.1)
        if np.linalg.norm(step)<1e-7:break
    residual=np.linalg.norm(p-center,axis=1)-radius_m
    rmse=float(np.sqrt(np.mean(residual**2)))
    delta=center[None,:]-p
    J=delta/np.maximum(1e-8,np.linalg.norm(delta,axis=1))[:,None]
    s=np.linalg.svd(J,compute_uv=False)
    condition=float(s[0]/max(s[-1],1e-12))
    return center,{"rmse_m":rmse,"condition":condition,"valid":bool(condition<100. and rmse<.03)}
