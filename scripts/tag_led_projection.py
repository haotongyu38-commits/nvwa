"""Project a measured tag-relative LED patch; geometry only, not visibility evidence."""
import cv2
import numpy as np


def project_led(T_cam_tag, corners_tag_m, K, D, image_size, *, min_area_px=32.):
    """Return projected polygon/mask, or None. Do not infer LED OFF from this."""
    try:
        T = np.asarray(T_cam_tag, np.float64)
        p = np.asarray(corners_tag_m, np.float64)
        K = np.asarray(K, np.float64)
        D = np.asarray(D, np.float64).reshape(-1)
        w, h = image_size
        if (T.shape != (4, 4) or p.shape != (4, 3) or K.shape != (3, 3)
                or D.size not in (4, 5, 8, 12, 14)
                or not all(np.isfinite(x).all() for x in (T, p, K, D))
                or not np.isfinite(min_area_px) or min_area_px <= 0
                or not isinstance(w, int) or not isinstance(h, int) or min(w, h) < 3
                or K[0, 0] <= 0 or K[1, 1] <= 0 or not np.allclose(K[2], [0, 0, 1])
                or abs(K[0, 1]) > 1e-8 or abs(K[1, 0]) > 1e-8
                or not np.allclose(T[3], [0, 0, 0, 1], atol=1e-8)):
            return None
        R, t = T[:3, :3], T[:3, 3]
        if not np.allclose(R.T @ R, np.eye(3), atol=1e-6) or abs(np.linalg.det(R)-1) > 1e-6:
            return None
        # LED corners are a measured planar patch in cyclic order; no guessed geometry.
        n = np.cross(p[1]-p[0], p[2]-p[0])
        norm = np.linalg.norm(n)
        if norm <= 1e-9 or abs(np.dot(n/norm, p[3]-p[0])) > 1e-5:
            return None
        if np.any((p @ R.T + t)[:, 2] <= 0):
            return None
        uv = cv2.projectPoints(p, cv2.Rodrigues(R)[0], t, K, D)[0].reshape(4, 2)
        if (not np.isfinite(uv).all() or np.any(uv < 1)
                or np.any(uv[:, 0] >= w-1) or np.any(uv[:, 1] >= h-1)):
            return None
        poly = uv.astype(np.float32)
        if not cv2.isContourConvex(poly) or abs(cv2.contourArea(poly)) < min_area_px:
            return None
        mask = np.zeros((h, w), dtype=np.uint8)
        cv2.fillConvexPoly(mask, np.rint(uv).astype(np.int32), 255)
        if cv2.countNonZero(mask) < min_area_px:
            return None
        return uv, mask
    except (ValueError, TypeError, OverflowError, cv2.error):
        return None


def self_test():
    K = np.array([[600., 0, 320], [0, 600, 240], [0, 0, 1]])
    D = np.zeros(5)
    T = np.eye(4); T[2, 3] = 1.
    patch = np.array([[.1, -.02, 0], [.2, -.02, 0], [.2, .02, 0], [.1, .02, 0]])
    result = project_led(T, patch, K, D, (640, 480))
    assert result is not None
    uv, mask = result
    assert np.allclose(uv, [[380, 228], [440, 228], [440, 252], [380, 252]])
    assert mask[240, 410] == 255 and mask[240, 320] == 0
    assert project_led(T, patch + [1, 0, 0], K, D, (640, 480)) is None
    behind = T.copy(); behind[2, 3] = -1.
    assert project_led(behind, patch, K, D, (640, 480)) is None
    assert project_led(T, patch[[0, 2, 1, 3]], K, D, (640, 480)) is None
    assert project_led(T, patch * .001, K, D, (640, 480)) is None
    invalid = T.copy(); invalid[0, 0] = 2
    assert project_led(invalid, patch, K, D, (640, 480)) is None
    nonplanar = patch.copy(); nonplanar[3, 2] = .02
    assert project_led(T, nonplanar, K, D, (640, 480)) is None
    print('PASS LED patch projection, mask, clipped, behind-camera, nonplanar and degenerate rejection')


if __name__ == '__main__':
    self_test()
