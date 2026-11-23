"""Conservative 2D landmark localization and map/odom transform algebra.

Full 6DoF field-feature factor optimization is a separate stage.
One cylinder/plane/step edge DOES NOT magically fix complete robot pose.
"""
from __future__ import annotations
import numpy as np

def solve_se2_from_points(local_xy,map_xy):
    """Rigid transform map<-local using >=2 distinct, corresponded point anchors."""
    local=np.asarray(local_xy,float); world=np.asarray(map_xy,float)
    if local.shape!=world.shape or local.ndim!=2 or local.shape[1]!=2 or len(local)<2:
        raise ValueError("need >=2 matched landmarks")
    if not np.all(np.isfinite(local)) or not np.all(np.isfinite(world)):
        raise ValueError("nonfinite")
    if np.linalg.norm(local-local.mean(0))<1e-6:
        raise ValueError("coincident landmarks")
    cx=local.mean(0); cy=world.mean(0)
    U,s,Vt=np.linalg.svd((local-cx).T@(world-cy))
    R=Vt.T@np.diag([1.,np.linalg.det(Vt.T@U.T)])@U.T
    t=cy-R@cx
    matrix=np.eye(3)
    matrix[:2,:2]=R;matrix[:2,2]=t
    residual=local@R.T+t-world
    rmse=float(np.sqrt(np.mean(np.sum(residual**2,axis=1))))
    return matrix,rmse

def map_to_odom(T_map_base,T_odom_base):
    a=np.asarray(T_map_base,float);b=np.asarray(T_odom_base,float)
    if a.shape!=(4,4) or b.shape!=(4,4):
        raise ValueError("SE3 4x4 required")
    return a@np.linalg.inv(b)
