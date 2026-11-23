"""Calibrated four-corner MEIC LOGO planar PnP with ambiguity checks."""
from __future__ import annotations
import numpy as np
import cv2

def estimate_logo_pose(image_corners,K,distortion,width_m,height_m,ambiguity_px=.3):
    """Return camera<-logo pose; status INVALID/AMBIGUOUS/VALID.

    Image corners in matching order: bottom-left, bottom-right, top-right, top-left
    in the physical logo local coordinate frame, NOT arbitrary bbox extrema.
    """
    uv=np.asarray(image_corners,float)
    K=np.asarray(K,float)
    if uv.shape!=(4,2) or K.shape!=(3,3) or width_m<=0 or height_m<=0:
        raise ValueError("bad input")
    if not np.all(np.isfinite(uv)):return {"status":"INVALID","reason":"NONFINITE"}
    x=width_m/2.;y=height_m/2.
    xyz=np.array([[-x,-y,0],[x,-y,0],[x,y,0],[-x,y,0]],dtype=np.float64)
    d=np.asarray(distortion,float)
    try:
        result=cv2.solvePnPGeneric(xyz,uv,K,d,flags=cv2.SOLVEPNP_IPPE)
    except cv2.error:
        return {"status":"INVALID","reason":"PNP_FAILED"}
    if not result[0]:
        return {"status":"INVALID","reason":"NO_SOLUTION"}
    candidates=[]
    for rvec,tvec in zip(result[1],result[2]):
        R=cv2.Rodrigues(rvec)[0]
        p=(xyz@R.T + tvec.reshape(1,3))
        if np.any(p[:,2]<=0):continue
        proj=cv2.projectPoints(xyz,rvec,tvec,K,d)[0].reshape(-1,2)
        rms=float(np.sqrt(np.mean(np.sum((proj-uv)**2,axis=1))))
        candidates.append((rms,rvec.reshape(3),tvec.reshape(3)))
    if not candidates:return {"status":"INVALID","reason":"BEHIND_CAMERA"}
    candidates.sort(key=lambda q:q[0])
    if len(candidates)>1 and candidates[1][0]-candidates[0][0]<ambiguity_px:
        return {"status":"AMBIGUOUS","reason":"PLANAR_IPPE_DOUBLE_SOLUTION",
                "best_rms_px":candidates[0][0]}
    rms,r,t=candidates[0]
    return {"status":"VALID","rvec":r,"tvec":t,"reprojection_rms_px":rms}
