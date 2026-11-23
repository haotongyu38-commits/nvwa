"""Bench-only camera optical-frame sphere fit, with a V3 *assumed* 210 mm diameter.

No ROS imports, no robot-frame pose, no grasp facts. Failure is explicit and never
reuses a previous pose. Radius is fixed by rule, not estimated from the image.
"""
from __future__ import annotations
import math
import numpy as np

RADIUS_M = 0.105  # V3 STONE_DIAMETER_M=0.210; fixed geometric prior


def fit_sphere(points_xyz, radius_m=RADIUS_M):
    """Return dict with center only after strict 3D surface consistency checks."""
    xyz = np.asarray(points_xyz, dtype=np.float64)
    if xyz.ndim != 2 or xyz.shape[1] != 3 or len(xyz) < 45:
        return {"valid": False, "reason": "INSUFFICIENT_SURFACE"}
    xyz = xyz[np.isfinite(xyz).all(axis=1) & (xyz[:, 2] > radius_m)]
    if len(xyz) < 45:
        return {"valid": False, "reason": "INSUFFICIENT_SURFACE"}
    if float(np.ptp(xyz[:, 2])) < 0.008:
        return {"valid": False, "reason": "FLAT_SURFACE"}
    center = np.array([np.median(xyz[:, 0]), np.median(xyz[:, 1]),
                       np.percentile(xyz[:, 2], 5) + radius_m], dtype=float)
    # Robust Gauss-Newton, deterministic, radius fixed to V3 specification.
    for _ in range(15):
        dif = center[None, :] - xyz
        norm = np.maximum(np.linalg.norm(dif, axis=1), 1e-8)
        residual = norm - radius_m
        w = np.minimum(1.0, 0.006 / np.maximum(np.abs(residual), 1e-9))
        jacobian = dif / norm[:, None]
        weighted = np.sqrt(w)
        try:
            delta = np.linalg.lstsq(jacobian * weighted[:, None],
                                    -residual * weighted, rcond=None)[0]
        except np.linalg.LinAlgError:
            return {"valid": False, "reason": "SINGULAR_SPHERE_FIT"}
        delta = np.clip(delta, -0.025, 0.025)
        center += delta
        if np.linalg.norm(delta) < 1e-6:
            break
    errors = np.abs(np.linalg.norm(xyz - center, axis=1) - radius_m)
    inliers = errors <= 0.008
    ratio = float(inliers.mean())
    rms = float(np.sqrt(np.mean(errors[inliers]**2))) if np.any(inliers) else math.inf
    if not np.isfinite(center).all() or center[2] <= radius_m:
        return {"valid": False, "reason": "INVALID_SPHERE_CENTER"}
    if ratio < 0.70 or rms > 0.004 or np.sum(inliers) < 40:
        return {"valid": False, "reason": "SPHERE_QUALITY", "inlier_ratio": ratio,
                "rms_m": rms}
    # An entire ball must be represented, not a tiny shiny patch on a plane.
    tangential = xyz[inliers, :2] - center[:2]
    if len(tangential) < 40 or np.ptp(tangential[:, 0]) < 0.035 or np.ptp(tangential[:, 1]) < 0.035:
        return {"valid": False, "reason": "INSUFFICIENT_SURFACE_COVERAGE"}
    quadrants = ((tangential[:, 0] >= 0).astype(int) +
                 2 * (tangential[:, 1] >= 0).astype(int))
    if len(set(quadrants.tolist())) < 4:
        return {"valid": False, "reason": "INSUFFICIENT_QUADRANTS"}
    return {"valid": True, "reason": "CAMERA_ONLY_ASSUMED_RADIUS",
            "center_m": [float(v) for v in center], "rms_m": rms,
            "inlier_ratio": ratio, "assumed_radius_m": float(radius_m),
            "range_m": float(np.linalg.norm(center)), "depth_m": float(center[2])}


def extract_surface(depth_m, bbox_xyxy, fx, fy, cx, cy, max_points=900, distortion=None):
    """Elliptical RGB-bbox gate; returns camera optical XYZ with depth foreground trim.

    Geometry is from the same validated RGB-D acquisition. No frame conversion.
    """
    depth = np.asarray(depth_m)
    h, w = depth.shape
    x0, y0, x1, y1 = [float(x) for x in bbox_xyxy]
    x0, y0 = max(0, x0), max(0, y0)
    x1, y1 = min(w-1, x1), min(h-1, y1)
    if x1-x0 < 8 or y1-y0 < 8 or min(fx, fy) <= 0:
        return np.empty((0, 3))
    step = max(1, int(math.sqrt(((x1-x0)*(y1-y0))/max_points)))
    u = np.arange(math.ceil(x0), math.floor(x1)+1, step)
    v = np.arange(math.ceil(y0), math.floor(y1)+1, step)
    uu, vv = np.meshgrid(u, v)
    midx, midy = (x1+x0)/2, (y1+y0)/2
    rx, ry = (x1-x0)/2, (y1-y0)/2
    mask = (((uu-midx)/rx)**2 + ((vv-midy)/ry)**2 <= .86**2)
    z = depth[vv, uu]
    mask &= np.isfinite(z) & (z > .15) & (z < 4.)
    if not np.any(mask):
        return np.empty((0, 3))
    zu = z[mask]
    # The closest foreground cap, not the desk behind it.
    near = float(np.percentile(zu, 15))
    keep = mask & (z <= near + 0.18)
    if distortion is not None and any(abs(float(d)) > 1e-12 for d in distortion):
        # CameraInfo K+D belongs to the original full-resolution RGB optical frame.
        # No bbox offset, resize, or guessed calibration allowed here.
        import cv2
        k = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
        pixels = np.stack((uu[keep], vv[keep]), axis=-1).astype(np.float64)
        rays = cv2.undistortPoints(pixels.reshape(-1,1,2), k,
                                   np.asarray(distortion, np.float64)).reshape(-1,2)
        xyz = np.column_stack((rays[:,0]*z[keep], rays[:,1]*z[keep], z[keep]))
    else:
        xyz = np.stack(((uu[keep]-cx)*z[keep]/fx,
                        (vv[keep]-cy)*z[keep]/fy,
                        z[keep]), axis=1)
    return xyz
