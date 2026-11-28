"""B54 offline geometry baseline; no network, no color, no motion authority."""
import numpy as np
import cv2


def depth_quality(z, roi=None):
    x = z if roi is None else z[roi[1]:roi[3], roi[0]:roi[2]]
    if not x.size:
        raise ValueError('empty ROI')
    valid = np.isfinite(x) & (x > 0)
    usable = valid & (x >= .35) & (x <= 4.)
    return dict(valid_fraction=float(valid.mean()), usable_fraction=float(usable.mean()),
                median_z_m=float(np.median(x[valid])) if valid.any() else None)


def structure(width, height, clipped=False):
    # Nominal manufacturing tolerance plus sampling allowance (engineering).
    if clipped:
        return 'PARTIAL'
    if abs(width-.20) <= .035 and abs(height-.20) <= .035:
        return 'TOP_SIZE_ONLY'
    if abs(width-.35) <= .045:
        if abs(height-.35) <= .045:
            return 'BASE_SIZE_ONLY'
        if abs(height-.70) <= .065:
            return 'TWO_BASE_HYPOTHESIS'
    return 'UNKNOWN'


def vertical_planes(z, k, d, up, stride=6, max_planes=8, roi=None):
    up = np.asarray(up, dtype=float)
    if up.shape != (3,) or not np.isfinite(up).all() or np.linalg.norm(up) < 1e-8:
        raise ValueError('invalid up vector')
    up /= np.linalg.norm(up)
    h, w = z.shape
    y, x = np.mgrid[0:h:stride, 0:w:stride]
    zz = z[y, x]
    good = np.isfinite(zz) & (zz >= .35) & (zz <= 4.)
    if roi is not None:
        good &= (x >= roi[0]) & (x < roi[2]) & (y >= roi[1]) & (y < roi[3])
    ij = np.argwhere(good)
    uv = np.column_stack((x[good], y[good])).astype(np.float64)
    if len(uv) < 40:
        return []
    rays = cv2.undistortPoints(uv.reshape(-1, 1, 2), k, d).reshape(-1, 2)
    pts = np.column_stack((rays, np.ones(len(rays)))) * zz[good, None]
    finite = np.isfinite(pts).all(axis=1)
    pts, ij = pts[finite], ij[finite]
    horizontal = pts - (pts @ up)[:, None]*up
    rng = np.random.default_rng(42)
    remain = np.arange(len(pts))
    result = []
    for _ in range(max_planes):
        if len(remain) < 40:
            break
        best = np.empty(0, dtype=int)
        for a, b in rng.choice(remain, size=(100, 2)):
            delta = horizontal[b]-horizontal[a]
            if np.linalg.norm(delta) < .08:
                continue
            normal = np.cross(delta, up)
            normal /= np.linalg.norm(normal)
            ids = remain[np.abs((pts[remain]-pts[a]) @ normal) <= .012]
            if len(ids) > len(best):
                best = ids
        if len(best) < 40:
            break
        # Refine in the plane perpendicular to gravity.
        q = horizontal[best]-horizontal[best].mean(axis=0)
        _, _, vh = np.linalg.svd(q, full_matrices=False)
        axis = vh[0] - up*np.dot(vh[0], up)
        if np.linalg.norm(axis) < 1e-8:
            break
        axis /= np.linalg.norm(axis)
        normal = np.cross(axis, up)
        center = pts[best].mean(axis=0)
        best = remain[np.abs((pts[remain]-center) @ normal) <= .012]
        # Separate disconnected coplanar regions on the actual depth grid.
        grid = np.zeros(good.shape, np.uint8)
        grid[tuple(ij[best].T)] = 1
        count, labels = cv2.connectedComponents(grid, connectivity=4)
        for label in range(1, count):
            ids = best[labels[tuple(ij[best].T)] == label]
            if len(ids) < 40:
                continue
            p = pts[ids]
            a, b = np.percentile(p @ axis, [1, 99])
            lo, hi = np.percentile(p @ up, [1, 99])
            width, height = float(b-a), float(hi-lo)
            if min(width, height) < .09:
                continue
            pixels = ij[ids]*stride
            y0, x0 = pixels.min(axis=0)
            y1, x1 = pixels.max(axis=0)
            bounds = roi or (0, 0, w, h)
            clipped = (x0 <= bounds[0]+stride or y0 <= bounds[1]+stride or
                       x1 >= bounds[2]-2*stride or y1 >= bounds[3]-2*stride)
            result.append(dict(width_m=width, height_m=height, clipped=bool(clipped),
                               hypothesis=structure(width, height, clipped), points=int(len(ids)),
                               bbox_xyxy=[int(x0), int(y0), int(x1), int(y1)],
                               center_m=p.mean(axis=0).tolist(), normal=normal.tolist(),
                               plane_median_residual_m=float(np.median(np.abs((p-center) @ normal)))))
        remain = remain[~np.isin(remain, best)]
    return result
