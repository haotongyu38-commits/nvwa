"""Conservative 2D footprint containment based on projected 3D cuboid vertices."""
from __future__ import annotations
import numpy as np

def projected_footprint(cuboid_vertices, T_map_object):
    v=np.asarray(cuboid_vertices,float)
    T=np.asarray(T_map_object,float)
    if v.ndim!=2 or v.shape[1]!=3 or T.shape!=(4,4):
        raise ValueError("shapes")
    return (v@T[:3,:3].T+T[:3,3])[:,:2]

def convex_polygon_covers_points(green_xy, points_xy, margin_m=0.):
    """Works for a CCW/CW convex polygon. Boundary is allowed if margin is zero."""
    g=np.asarray(green_xy,float); p=np.asarray(points_xy,float)
    if g.ndim!=2 or g.shape[1]!=2 or len(g)<3 or p.ndim!=2 or p.shape[1]!=2:
        raise ValueError("polygon shape")
    if margin_m<0:raise ValueError("negative margin")
    if not np.all(np.isfinite(g)) or not np.all(np.isfinite(p)):raise ValueError("NaN")
    edges=np.roll(g,-1,axis=0)-g
    lens=np.linalg.norm(edges,axis=1)
    if np.any(lens<1e-9):raise ValueError("zero-length edge")
    area=np.sum(g[:,0]*np.roll(g[:,1],-1)-np.roll(g[:,0],-1)*g[:,1])
    if abs(area)<1e-9:raise ValueError("degenerate polygon")
    sign=1 if area>0 else -1
    for i,e in enumerate(edges):
        signed=sign*(e[0]*(p[:,1]-g[i,1])-e[1]*(p[:,0]-g[i,0]))/lens[i]
        if np.any(signed < margin_m-1e-9):return False
    return True
