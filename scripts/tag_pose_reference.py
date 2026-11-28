"""B53-02 CPU reference geometry; not a ROS authority or actuation interface.

Input corners must already be in the IPPE square object-point order below.
Do not visually sort decoded corners; verify decoder convention by rotation tests.
Depth samples, if supplied, must be aligned optical-axis Z in metres from the
same exposure/calibration, inside the observed tag (not surrounding material).
"""
from dataclasses import dataclass
import cv2
import numpy as np


@dataclass
class Result:
    reason: str
    T_cam_tag: object = None
    reprojection_px: object = None
    depth_error_m: object = None


def square(size):
    h = size / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)


def rigid(T):
    T = np.asarray(T, dtype=np.float64)
    return (T.shape == (4, 4) and np.isfinite(T).all()
            and np.allclose(T[3], [0, 0, 0, 1], atol=1e-8)
            and np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-6)
            and abs(np.linalg.det(T[:3, :3]) - 1) < 1e-6)


def compose_br_tr(T_br_cam, T_cam_tag, T_tr_tag):
    if not all(rigid(x) for x in (T_br_cam, T_cam_tag, T_tr_tag)):
        raise ValueError('invalid measured rigid transform')
    return np.asarray(T_br_cam) @ T_cam_tag @ np.linalg.inv(T_tr_tag)


def estimate(corners, K, D, size_m, image_size, *, depth_samples=None,
             max_error_px=2., min_gap_px=.5, max_depth_error_m=.025,
             min_depth_gap_m=.01):
    """Return UNKNOWN on ambiguous solutions, invalid inputs or depth conflict.

    Thresholds are provisional diagnostic settings, not hardware acceptance.
    K/D must match the actual image; rectified images use D=0.
    """
    try:
        p = np.asarray(corners, np.float64)
        K = np.asarray(K, np.float64)
        D = np.asarray(D, np.float64).reshape(-1)
        w, h = image_size
        limits = np.array([size_m, max_error_px, min_gap_px,
                           max_depth_error_m, min_depth_gap_m])
        if (p.shape != (4, 2) or K.shape != (3, 3) or D.size not in (4, 5, 8, 12, 14)
                or not all(np.isfinite(x).all() for x in (p, K, D, limits))
                or np.any(limits <= 0) or w < 3 or h < 3
                or K[0, 0] <= 0 or K[1, 1] <= 0 or not np.allclose(K[2], [0, 0, 1])
                or abs(K[0, 1]) > 1e-8 or abs(K[1, 0]) > 1e-8):
            return Result('INVALID_CALIBRATION_OR_INPUT')
        contour = p.astype(np.float32)
        if (np.any(p < 1) or np.any(p[:, 0] >= w - 1) or np.any(p[:, 1] >= h - 1)
                or not cv2.isContourConvex(contour) or abs(cv2.contourArea(contour)) < 16):
            return Result('INVALID_QUAD')
        rays = depths = None
        if depth_samples is not None:
            samples = np.asarray(depth_samples, np.float64)
            if (samples.ndim != 2 or samples.shape[1] != 3 or len(samples) < 4
                    or not np.isfinite(samples).all() or np.any(samples[:, 2] <= 0)
                    or len(np.unique(samples[:, :2], axis=0)) != len(samples)
                    or any(cv2.pointPolygonTest(contour, tuple(uv), True) < 1
                           for uv in samples[:, :2])):
                return Result('INVALID_DEPTH_SUPPORT')
            # Require spatially distributed support, not repeated center pixels.
            hull = cv2.convexHull(samples[:, :2].astype(np.float32))
            if cv2.contourArea(hull) < .1 * abs(cv2.contourArea(contour)):
                return Result('INVALID_DEPTH_SUPPORT')
            xy = cv2.undistortPoints(samples[:, :2].reshape(-1, 1, 2), K, D).reshape(-1, 2)
            rays = np.column_stack((xy, np.ones(len(xy))))
            depths = samples[:, 2]
        obj = square(size_m)
        _, rv, tv, _ = cv2.solvePnPGeneric(obj, p, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        candidates = []
        for r, t in zip(rv, tv):
            R = cv2.Rodrigues(r)[0]
            t = t.reshape(3)
            if not np.isfinite(R).all() or not np.isfinite(t).all():
                continue
            if np.any((obj @ R.T + t)[:, 2] <= 0):
                continue
            projected = cv2.projectPoints(obj, r, t, K, D)[0].reshape(4, 2)
            error = float(np.sqrt(np.mean(np.sum((projected - p) ** 2, axis=1))))
            if not np.isfinite(error) or error > max_error_px:
                continue
            depth_error = None
            if rays is not None:
                n = R[:, 2]
                denom = rays @ n
                if np.any(np.abs(denom) < 1e-6):
                    continue
                z = (n @ t) / denom
                if np.any(z <= 0):
                    continue
                depth_error = float(np.max(np.abs(z - depths)))
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = R, t
            candidates.append((error, depth_error, T))
        if not candidates:
            return Result('NO_VALID_PNP')
        if rays is not None:
            candidates.sort(key=lambda c: c[1])
            if candidates[0][1] > max_depth_error_m:
                return Result('DEPTH_CONFLICT')
            if len(candidates) > 1 and candidates[1][1] - candidates[0][1] < min_depth_gap_m:
                candidates = [c for c in candidates if c[1] <= max_depth_error_m]
                candidates.sort(key=lambda c: c[0])
                if len(candidates) > 1 and candidates[1][0] - candidates[0][0] < min_gap_px:
                    return Result('AMBIGUOUS')
            # Depth alone may disambiguate; otherwise reprojection must separate.
        else:
            candidates.sort(key=lambda c: c[0])
            if len(candidates) > 1 and candidates[1][0] - candidates[0][0] < min_gap_px:
                return Result('AMBIGUOUS')
        error, depth_error, T = candidates[0]
        return Result('POSE_CANDIDATE', T, error, depth_error)
    except (ValueError, TypeError, OverflowError, cv2.error):
        return Result('INVALID_INPUT_OR_SOLVER')


def self_test():
    K = np.array([[600., 0, 320], [0, 600, 240], [0, 0, 1]])
    D = np.array([.04, -.01, .001, -.001, 0.])
    obj = square(.16)
    r, t = np.array([.45, -.3, .12]), np.array([.04, -.02, .8])
    p = cv2.projectPoints(obj, r, t, K, D)[0].reshape(4, 2)
    R = cv2.Rodrigues(r)[0]
    inner = obj * .65
    uv = cv2.projectPoints(inner, r, t, K, D)[0].reshape(4, 2)
    z = (inner @ R.T + t)[:, 2]
    samples = np.column_stack((uv, z))
    result = estimate(p, K, D, .16, (640, 480), depth_samples=samples)
    assert result.reason == 'POSE_CANDIDATE', result.reason
    assert np.linalg.norm(result.T_cam_tag[:3, 3] - t) < 1e-6
    assert np.allclose(result.T_cam_tag[:3, :3], R, atol=1e-6)
    wrong = samples.copy(); wrong[:, 2] += .2
    assert estimate(p, K, D, .16, (640, 480), depth_samples=wrong).reason == 'DEPTH_CONFLICT'
    assert estimate(p, K, D, .16, (640, 480), depth_samples=np.repeat(samples[:1], 4, axis=0)).reason == 'INVALID_DEPTH_SUPPORT'
    flat = cv2.projectPoints(obj, np.zeros(3), np.array([0., 0., 1.]), K, np.zeros(5))[0].reshape(4, 2)
    assert estimate(flat, K, np.zeros(5), .16, (640, 480)).reason == 'AMBIGUOUS'
    assert estimate(p[[0, 2, 1, 3]], K, D, .16, (640, 480)).reason == 'INVALID_QUAD'
    assert estimate(p, K, D, 0., (640, 480)).T_cam_tag is None
    base = np.eye(4); base[0, 3] = .1
    mount = np.eye(4); mount[1, 3] = .2
    br_tr = compose_br_tr(base, result.T_cam_tag, mount)
    assert np.allclose(br_tr @ mount, base @ result.T_cam_tag)
    print('PASS synthetic IPPE, aligned depth conflict, ambiguity, quad and transform tests')


if __name__ == '__main__':
    self_test()
