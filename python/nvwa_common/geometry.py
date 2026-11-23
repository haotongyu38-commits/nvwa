"""R8 bottom-centered cuboid conventions and observed-plane intersections."""
import numpy as np

def cuboid_corners(edge):
    if edge <= 0: raise ValueError("edge")
    h=edge/2
    return np.array([[-h,-h,0],[h,-h,0],[h,h,0],[-h,h,0],
                     [-h,-h,edge],[h,-h,edge],[h,h,edge],[-h,h,edge]],float)

def intersect_three_planes(planes):
    p=np.asarray(planes,float)
    if p.shape!=(3,4): raise ValueError("3x4")
    n=p[:,:3]
    lengths=np.linalg.norm(n,axis=1)
    if np.any(lengths<1e-12): return None
    a=n/lengths[:,None]
    s=np.linalg.svd(a,compute_uv=False)
    if s[-1]/s[0]<1e-3: return None
    return np.linalg.solve(a,-p[:,3]/lengths)

def kabsch(model,observed):
    x=np.asarray(model,float); y=np.asarray(observed,float)
    if x.shape!=y.shape or x.ndim!=2 or x.shape[1]!=3 or len(x)<3: raise ValueError("shape")
    if np.linalg.matrix_rank(x-x.mean(0))<2: raise ValueError("degenerate")
    cx=x.mean(0); cy=y.mean(0)
    u,s,vt=np.linalg.svd((x-cx).T@(y-cy))
    r=vt.T@np.diag([1,1,np.linalg.det(vt.T@u.T)])@u.T
    return r,cy-r@cx
